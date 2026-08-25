# Debug support implementation

This document describes the core changes that make external debugging possible in
SCOoOTER. The external command and status interface is documented separately in
[SCOoOTER debug interface](../debug_interface.md). Here the focus is why each
internal feature is needed and how it changes processor behavior.

Debug support is implemented at architectural retirement boundaries. A hart stops
accepting new work, drains work that is already in flight, records its next
architectural PC, and only then reports itself halted. This is important for an
out-of-order core: stopping fetch alone would leave older instructions able to
change registers, CSRs, or memory after a debugger had started inspecting them.

## Configuration and interface exposure

The implementation is conditional on `SCOOOTER_DEBUG`. The `DEBUG=1` Makefile
option defines it in [`core/Makefile`](../../core/Makefile), and the configuration
switch is described in [`Config.bsv`](../../core/src/Config.bsv). When it is not
defined, the debug ports and their supporting state are omitted from the design.

The protocol types and per-hart `DebugHartIFC` are declared in
[`Interfaces.bsv`](../../core/src/src_core/Interfaces.bsv). Each core exports one
interface per thread from
[`SCOOOTER_riscv.bsv`](../../core/src/src_core/SCOOOTER_riscv.bsv), while
[`Dave.bsv`](../../core/src/src_core/Dave.bsv) preserves the CPU and thread
dimensions when exposing those interfaces from a multicore system. The optional
`SCOOOTER_NUM_CPU` and `SCOOOTER_NUM_THREADS` definitions in `Config.bsv` allow an
integration build to select the same topology that its debug module describes.

`DebugRequest` and `DebugResponse` use decoupled request and response FIFOs. This
allows a transport bridge to have different timing from the core while preserving
one ordered response for every abstract register request.

## Halting at a stable architectural boundary

The per-hart halt state machine is in `manage_debug_hart` and `capture_debug_pc`
in [`SCOOOTER_riscv.bsv`](../../core/src/src_core/SCOOOTER_riscv.bsv). A halt
request has three observable phases:

1. `drive_debug_stall` prevents the selected hart from introducing more work.
2. Existing instructions and memory writes are allowed to complete.
3. The current architectural PC is copied to `dpc`, after which `halted` becomes
   true and abstract register access is enabled.

Stopping new work requires changes at both ends of the instruction path.
[`Fetch.bsv`](../../core/src/src_core/frontend/Fetch.bsv) stops issuing instruction
memory reads for the selected hart. Instructions that were fetched before the
request can already be in the shared decode path, so
[`Issue.bsv`](../../core/src/src_core/exec_core/Issue.bsv) removes those decoded
instructions without allocating reservation-station or reorder-buffer entries.
Other harts can continue to issue.

The halt controller determines when older work has drained through
`BackendIFC.debug_hart_quiescent`. The implementation in
[`ReorderBuffer.bsv`](../../core/src/src_core/backend/ReorderBuffer.bsv) searches
every ROB bank for entries belonging to the selected hart. Memory completion is
checked separately through `ExecCoreIFC.memory_quiescent` in
[`ExecCore.bsv`](../../core/src/src_core/exec_core/ExecCore.bsv). The store-buffer
`empty` method in [`StoreBuffer.bsv`](../../core/src/src_core/exec_core/StoreBuffer.bsv)
therefore checks both its internal and pending queues. Since the store buffer is
shared within a core, a halt waits for all queued stores to finish; this ensures
that no accepted store remains externally pending when architectural state is
presented to the debugger. This also means that in a multi-hart system a hart can only
be halted when the other harts do not keep the store buffer non-empty.

The PC reported for an external halt comes from `Commit.debug_pc` in
[`Commit.bsv`](../../core/src/src_core/backend/Commit.bsv). `next_pc_r` tracks the
next instruction at the architectural boundary and is initialized to `RESETVEC`,
so a halt before the first retirement still produces a defined `dpc`. SCOoOTER
stores internal PCs without the two fixed low alignment bits; conversion to the
byte-addressed `dpc` restores those zero bits.

## Integer register access

Abstract register numbers `0x1000` through `0x101f` are dispatched to the
committed integer register file by `process_debug_request` in
[`SCOOOTER_riscv.bsv`](../../core/src/src_core/SCOOOTER_riscv.bsv). Access is only
processed while the hart reports `halted`, so it cannot race normal commit writes.

Both architectural register-file implementations expose dedicated debug methods
in [`RegFileArch.bsv`](../../core/src/src_core/backend/regfile/RegFileArch.bsv):

- the Ariane/latch-backed implementation uses its first read and write ports;
- the flip-flop implementation uses the last EHR write port, after the normal
  commit ports; and
- both return zero for `x0` and ignore writes to it.

The methods operate on the committed register file rather than the speculative
register file. Reads therefore show retired state, and writes become the state
from which execution continues after resume.

## CSR and debug-register access

Abstract register numbers below `0x1000` are interpreted as 12-bit CSR addresses.
The request dispatcher calls the CSR methods routed through
[`Backend.bsv`](../../core/src/src_core/backend/Backend.bsv). Reads return
`supported=False` for unimplemented addresses. Writes first call
`debug_write_supported`, which uses the CSR file's writable-address map and keeps
read-only CSRs from being reported as successful writes.

[`CSRFile.bsv`](../../core/src/src_core/backend/regfile/CSRFile.bsv) extends the
normal machine-CSR map with the debug-only registers `dcsr` (`0x7b0`) and `dpc`
(`0x7b1`). They need dedicated storage because neither exists in normal machine
execution, but the halt, resume, step, and `ebreak` features all exchange state
through them.

The write helpers in `CSRFile.bsv` make the implemented WARL behavior explicit:

- `mstatus_write_value` retains only the implemented machine-mode fields;
- `mie_write_value` retains `MEIE`, `MTIE`, and `MSIE`;
- `aligned_pc_write_value` clears the low two PC bits because compressed
  instructions are not implemented;
- `dcsr_write_value` accepts `ebreakm` and `step`, fixes `prv` to M-mode, and
  clears the unsupported S-mode and U-mode `ebreak` controls; and
- `dpc_write_value` applies the same instruction alignment as `mepc`.

Normal CSR instructions and abstract debug writes share the machine-CSR write
helpers. Consequently, writing a CSR through the debugger has the same field
normalization as writing it through an executed CSR instruction.

## Resume and PC changes

On `resumereq`, the controller reads `dpc`, converts it to SCOoOTER's internal
word-addressed PC, and sends it to `Commit.debug_redirect`. This path in
[`Commit.bsv`](../../core/src/src_core/backend/Commit.bsv) uses the existing epoch
and frontend redirection mechanism, so prefetched state from before the halt is
invalidated and fetching restarts at the debugger-selected address. The current
return-address-stack metadata is preserved because `dpc` changes the execution PC,
not the predictor's call history.

The redirect is collected across harts by `redirect_debug_resume` in
[`SCOOOTER_riscv.bsv`](../../core/src/src_core/SCOOOTER_riscv.bsv), allowing each
hart to resume at its own `dpc` without adding a separate frontend redirect path.

## Single stepping

When a hart resumes with `dcsr.step` set, `rg_debug_step_active` marks that hart as
stepping. `drive_debug_control` forwards the state to the commit stage. The first
valid instruction for that hart is allowed to retire, including its architectural
side effects. `Commit.consume_instructions` then forces a redirect to the
instruction's actual next PC even when branch prediction was correct. The redirect
increments the hart epoch and flushes younger speculative instructions, while the
per-hart `done` flag prevents another instruction from the same retirement bundle
from committing. Predictor history and misprediction counters are only updated for
an actual predicted-PC mismatch, not for this debug-induced redirect.

Commit emits a debug event with `dcsr.cause=4` and the post-instruction PC. The
top-level controller records that PC in `dpc`, drains any remaining work, and
returns to the halted state. Interrupt entry is suppressed while the step is
active, so an interrupt cannot replace the one instruction selected for the step.
If that instruction traps, its normal exception state updates still occur and the
recorded `dpc` is the next PC selected by exception handling.

## `ebreak` entry

`drive_debug_control` also forwards `dcsr.ebreakm` to commit. When an `ebreak`
reaches retirement with this bit set, the breakpoint exception is converted into
a debug event in [`Commit.bsv`](../../core/src/src_core/backend/Commit.bsv). The
event records the address of the `ebreak` in `dpc` and sets `dcsr.cause=1`, allowing
the debugger to inspect or replace the instruction before resuming. Younger work
is flushed through the same redirect mechanism used for other precise control-flow
changes. With `dcsr.ebreakm` clear, `ebreak` retains its normal machine-mode
exception behavior.

Debug events are latched for one cycle before the top-level state machine consumes
them. This keeps the commit method's event generation separate from the CSR write
that records `dpc` and `dcsr.cause`.

## Reset and per-hart status

Each hart owns `halted`, `step_active`, and sticky `havereset` state in
[`SCOOOTER_riscv.bsv`](../../core/src/src_core/SCOOOTER_riscv.bsv). `havereset`
starts true and remains true until `ackhavereset` is asserted. The CPU/thread
vectors in `Top`, `DaveIFC`, and `Dave.bsv` preserve independent control and status
for every hart, even though memory-drain checks use core-shared execution state.

## Scope of the implementation

The core exposes the abstract hart endpoint, not a Debug Transport Module or Debug
Module. A system integration supplies the JTAG/DTM/DM side and translates its
commands into `DebugHartIFC`. The current endpoint covers run control, reset status,
committed integer registers, implemented machine CSRs, `dcsr`, and `dpc`. Abstract
memory commands, trigger CSRs, debug ROM execution, and privilege modes below
M-mode are outside this implementation.
