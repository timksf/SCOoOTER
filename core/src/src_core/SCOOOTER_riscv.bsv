package SCOOOTER_riscv;

/*

Toplevel module for a single core. Cores are combined into multicore systems by DAVE.

*/

import Vector::*;
import Interfaces::*;
import Types::*;
import Inst_Types::*;
import GetPut::*;
import Connectable :: *;
import RWire :: *;
import Frontend::*;
import ExecCore::*;
import Backend::*;

`ifdef SYNTH_SEPARATE
    (* synthesize *)
`endif
module mkSCOOOTER_riscv(Top);

    // instantiate the three main components
    let fe <- mkFrontend();
    let ec <- mkExecCore();
    let be <- mkBackend();

    `ifndef SCOOOTER_DISABLE_DEBUG
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_halt_pending <- replicateM(mkReg(False));
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_capture_pending <- replicateM(mkReg(False));
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_dpc_override <- replicateM(mkReg(False));
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_halted <- replicateM(mkReg(False));
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_step_active <- replicateM(mkReg(False));
        Vector#(NUM_THREADS, Reg#(Bit#(3))) rg_debug_halt_cause <- replicateM(mkReg(3));
        Vector#(NUM_THREADS, Reg#(Bit#(XLEN))) rg_debug_dpc <- replicateM(mkReg(fromInteger(valueOf(RESETVEC))));
        Vector#(NUM_THREADS, Reg#(Bit#(XLEN))) rg_debug_dcsr <- replicateM(mkReg(32'h40000003));
        Vector#(NUM_THREADS, Wire#(Bool)) w_debug_halt_request <- replicateM(mkDWire(False));
        Vector#(NUM_THREADS, Wire#(Bool)) w_debug_resume_request <- replicateM(mkDWire(False));
        Vector#(NUM_THREADS, RWire#(Bit#(PCLEN))) w_debug_resume_pc <- replicateM(mkRWire);

        function Bool debug_resume_pending();
            Bool pending = False;
            for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1) begin
                pending = pending || isValid(w_debug_resume_pc[i].wget);
            end
            return pending;
        endfunction

        function Bit#(XLEN) dcsr_with_cause(Bit#(XLEN) dcsr, Bit#(3) cause);
            return (dcsr & 32'hfffffe3f) | (zeroExtend(cause) << 6);
        endfunction
    `endif

    // connect BE to FE
    mkConnection(be.train, fe.train); // train predictors
    rule commit_to_fetch;
        fe.redirect(be.redirect_pc()); // redirect PC
    endrule


    // connect EC to BE
    mkConnection(ec.csr_write, be.csr_write); // csr writing
    mkConnection(ec.csr_read, be.csr_read); // csr reading
    mkConnection(be.read_registers, ec.read_committed); // register reading
    // pass result bus
    rule propagate_result_bus;
        be.res_bus(ec.res_bus());
    endrule
    rule commit_to_exec; // flush exec units with state
        ec.flush(Vector::map(isValid, be.redirect_pc()));
    endrule
    rule connect_rob_issue; // connect ROB feedback to ec
        ec.rob_free(be.rob_free());
        ec.rob_current_tail_idx(be.current_tail_idx());
    endrule
    rule connect_rob_issue2; // forward ROB reservations to BE
        let req = ec.get_reservation();
        uncurry(be.reserve)(req);
    endrule

    `ifndef SCOOOTER_DISABLE_DEBUG
        rule drive_debug_control;
            Vector#(NUM_THREADS, Bool) step = ?;
            Vector#(NUM_THREADS, Bool) ebreakm = ?;
            for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1) begin
                step[i] = rg_debug_step_active[i];
                ebreakm[i] = unpack(rg_debug_dcsr[i][15]);
            end
            be.debug_control(step, ebreakm);
        endrule

        rule drive_debug_stall;
            Vector#(NUM_THREADS, Bool) stall = ?;
            for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1) begin
                stall[i] = rg_debug_halt_pending[i] || rg_debug_halted[i] || w_debug_halt_request[i];
            end
            fe.debug_stall(stall);
            ec.debug_stall(stall);
        endrule

        for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1) begin
            rule manage_debug_hart if(!rg_debug_capture_pending[i]);
                Bool next_pending = rg_debug_halt_pending[i];
                Bool next_halted = rg_debug_halted[i];
                Bool next_step_active = rg_debug_step_active[i];

                if(be.debug_events[i] matches tagged Valid .debug_event) begin
                    next_pending = True;
                    next_step_active = False;
                    rg_debug_dpc_override[i] <= True;
                    rg_debug_dpc[i] <= debug_event.dpc;
                    rg_debug_halt_cause[i] <= debug_event.cause;
                end
                else if(!rg_debug_halted[i] && w_debug_halt_request[i]) begin
                    next_pending = True;
                    next_step_active = False;
                    rg_debug_dpc_override[i] <= False;
                    rg_debug_halt_cause[i] <= 3;
                end
                if(rg_debug_halt_pending[i] && be.debug_hart_quiescent(fromInteger(i)) && ec.memory_quiescent) begin
                    next_pending = False;
                    rg_debug_capture_pending[i] <= True;
                end
                if(rg_debug_halted[i] && w_debug_resume_request[i] && !w_debug_halt_request[i]) begin
                    next_pending = False;
                    next_halted = False;
                    next_step_active = unpack(rg_debug_dcsr[i][2]);
                    w_debug_resume_pc[i].wset(truncateLSB(rg_debug_dpc[i]));
                end

                rg_debug_halt_pending[i] <= next_pending;
                rg_debug_halted[i] <= next_halted;
                rg_debug_step_active[i] <= next_step_active;
            endrule

            rule capture_debug_pc if(rg_debug_capture_pending[i]);
                rg_debug_capture_pending[i] <= False;
                rg_debug_dpc_override[i] <= False;
                rg_debug_halted[i] <= True;
                if(!rg_debug_dpc_override[i]) begin
                    rg_debug_dpc[i] <= {be.debug_pc[i], 2'b00};
                end
                rg_debug_dcsr[i] <= dcsr_with_cause(rg_debug_dcsr[i], rg_debug_halt_cause[i]);
            endrule
        end

        rule redirect_debug_resume if(debug_resume_pending);
            Vector#(NUM_THREADS, Maybe#(Bit#(PCLEN))) redirect = replicate(tagged Invalid);
            Bool valid = False;
            for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1) begin
                redirect[i] = w_debug_resume_pc[i].wget;
                valid = valid || isValid(redirect[i]);
            end
            if(valid) begin
                be.debug_redirect(redirect);
            end
        endrule
    `endif


    // connect EC to FE
    mkConnection(ec.decoded_inst, fe.decoded_inst); // instruction passing


    // wire interrupt signals to core
    Vector#(NUM_THREADS, Vector#(3, Wire#(Bool))) int_mask <- replicateM(replicateM(mkBypassWire()));
    rule push_int;
        be.int_flags(Vector::map(Vector::readVReg,int_mask));
    endrule

    `ifndef SCOOOTER_DISABLE_DEBUG
        Vector#(NUM_THREADS, ScoooterDebugHartIFC) debug_hart_ports;
        for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1) begin
            debug_hart_ports[i] = interface ScoooterDebugHartIFC;
            method halt_request = w_debug_halt_request[i]._write;
            method resume_request = w_debug_resume_request[i]._write;

            method halted = rg_debug_halted[i];
            method running = !rg_debug_halted[i];

            method ActionValue#(Bit#(XLEN)) read_register(Bit#(16) regno) if(rg_debug_halted[i]);
                actionvalue
                    if(regno >= 16'h1000 && regno <= 16'h101f) begin
                        let value <- be.debug_read_register(fromInteger(i), truncate(regno));
                        return value;
                    end
                    else if(regno == 16'h07b0) begin
                        return rg_debug_dcsr[i];
                    end
                    else if(regno == 16'h07b1) begin
                        return rg_debug_dpc[i];
                    end
                    else if(regno <= 16'h0fff) begin
                        return fromMaybe(0, be.debug_read_csr(fromInteger(i), truncate(regno)));
                    end
                    else begin
                        return 0;
                    end
                endactionvalue
            endmethod

            method Action write_register(Bit#(16) regno, Bit#(XLEN) value) if(rg_debug_halted[i]);
                if(regno >= 16'h1000 && regno <= 16'h101f) begin
                    be.debug_write_register(fromInteger(i), truncate(regno), value);
                end
                else if(regno == 16'h07b0) begin
                    rg_debug_dcsr[i] <= 32'h40000003 | (value & 32'h0000b004);
                end
                else if(regno == 16'h07b1) begin
                    rg_debug_dpc[i] <= {value[31:1], 1'b0};
                end
                else if(regno <= 16'h0fff) begin
                    be.debug_write_csr(fromInteger(i), truncate(regno), value);
                end
            endmethod
            endinterface;
        end
    `endif

    // DExIE signals
    `ifdef DEXIE
        interface DExIEIfc dexie;
            method Action stall_signals(Bool control, Bool store);
                Bool memu_stall = control || store;
                Bool commit_stall = control;
                be.dexie_stall(commit_stall);
                ec.dexie_stall(memu_stall);
            endmethod
            method Vector#(ISSUEWIDTH, Maybe#(DexieReg)) regw = be.dexie.regw;
            method Vector#(ISSUEWIDTH, Maybe#(DexieCF)) cf = be.dexie.cf();
            interface memw = ec.dexie_memw();
        endinterface
    `endif

    // interrupt interface from external world
    method Action sw_int(Vector#(NUM_THREADS, Bool) b); for(Integer i = 0; i < valueOf(NUM_THREADS); i=i+1) int_mask[i][2]._write(b[i]); endmethod
    method Action timer_int(Vector#(NUM_THREADS, Bool) b); for(Integer i = 0; i < valueOf(NUM_THREADS); i=i+1) int_mask[i][1]._write(b[i]); endmethod
    method Action ext_int(Vector#(NUM_THREADS, Bool) b); for(Integer i = 0; i < valueOf(NUM_THREADS); i=i+1) int_mask[i][0]._write(b[i]); endmethod

    // branch efficacy signals
    `ifdef EVA_BR
        method UInt#(XLEN) correct_pred_br = be.correct_pred_br;
        method UInt#(XLEN) wrong_pred_br = be.wrong_pred_br;
        method UInt#(XLEN) correct_pred_j = be.correct_pred_j;
        method UInt#(XLEN) wrong_pred_j = be.wrong_pred_j;
    `endif

    // memory access
    interface write_d = ec.write;
    interface read_d = ec.read;
    interface read_i = fe.read_inst;

    // HART ID
    method Action hart_id(Bit#(TLog#(TMul#(NUM_CPU, NUM_THREADS))) in) = be.hart_id(in);

    `ifndef SCOOOTER_DISABLE_DEBUG
        interface debug_harts = debug_hart_ports;
    `endif

endmodule

endpackage
