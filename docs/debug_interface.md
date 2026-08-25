# SCOoOTER debug interface

This is the external hardware interface for SCOoOTER debug support. It is just an
abstract command endpoint for use with an externally supplied JTAG - DTM - DM chain.
The corresponding core behavior is described in
[Debug support implementation](architecture/debug_support.md).

## Enabling the interface

Compile with `SCOOOTER_DEBUG`. Without that define, `Top` and `DaveIFC` do not
contain debug ports. A core with `NUM_THREADS` harts exposes:

```bsv
Vector#(NUM_THREADS, DebugHartIFC)
```

`DaveIFC` adds one such vector per CPU.

## Hart interface

```bsv
interface DebugHartIFC;
    method Action haltreq(Bool value);
    method Action resumereq(Bool value);
    method Action ackhavereset(Bool value);

    method Bool halted;
    method Bool running;
    method Bool havereset;

    interface Server#(DebugRequest, DebugResponse) abstract;
endinterface
```

`haltreq` and `resumereq` are level signals supplied by the bridge. A halt is
reported only after the pipeline has drained. `resumereq` is acted on while
the hart is halted. `ackhavereset` clears the sticky reset indication.

`havereset` is asserted after core reset and remains asserted until
acknowledged. The bridge should forward the indication to its reset-status
logic and issue `ackhavereset(True)` when that status has been consumed.

## Abstract access

`DebugRequest.regno` uses the RISC-V debug register-number convention:

| Register numbers | Meaning |
|---|---|
| `0x1000`–`0x101f` | committed `x0`–`x31` |
| `0x0000`–`0x0fff` | CSR number, including debug-only `dcsr=0x7b0` and `dpc=0x7b1` |
| all others | unsupported |

Requests are accepted only while `halted` is true. The endpoint returns one
`DebugResponse` for each request, in order:

```bsv
typedef struct {
    Bit#(16) regno;
    Bool write;
    Bit#(XLEN) data;
} DebugRequest;

typedef struct {
    Bit#(XLEN) data;
    Bool supported;
} DebugResponse;
```

For a read, `data` contains the register value. For a write, `data` is
ignored in the response. `supported=False` means that the register is not
implemented or that the requested write is read-only; the bridge must
translate it to its transport's unsupported-access error. Unsupported reads
must not be converted to a successful zero-valued read.

The request and response sides are decoupled `Server` FIFOs. A bridge may
queue requests, but must preserve request/response order and provide the
response before issuing a new command that depends on the previous access.
