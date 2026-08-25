package SCOOOTER_riscv;

/*

Toplevel module for a single core. Cores are combined into multicore systems by DAVE.

*/

import Vector::*;
import Interfaces::*;
import Types::*;
import Inst_Types::*;
import GetPut::*;
import FIFOF::*;
import ClientServer::*;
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

    `ifdef SCOOOTER_DEBUG
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_halt_pending <- replicateM(mkReg(False));
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_capture_pending <- replicateM(mkReg(False));
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_entry_recorded <- replicateM(mkReg(False));
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_halted <- replicateM(mkReg(False));
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_step_active <- replicateM(mkReg(False));
        Vector#(NUM_THREADS, Reg#(Bool)) rg_debug_havereset <- replicateM(mkReg(True));
        Vector#(NUM_THREADS, Wire#(Bool)) w_debug_halt_request <- replicateM(mkDWire(False));
        Vector#(NUM_THREADS, Wire#(Bool)) w_debug_resume_request <- replicateM(mkDWire(False));
        Vector#(NUM_THREADS, Wire#(Bool)) w_debug_ack_havereset <- replicateM(mkDWire(False));
        Vector#(NUM_THREADS, RWire#(Bit#(PCLEN))) w_debug_resume_pc <- replicateM(mkRWire);
        Vector#(NUM_THREADS, FIFOF#(DebugRequest)) f_debug_request <- replicateM(mkFIFOF);
        Vector#(NUM_THREADS, FIFOF#(DebugResponse)) f_debug_response <- replicateM(mkFIFOF);

        function Bool debug_resume_pending();
            Bool pending = False;
            for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1) begin
                pending = pending || isValid(w_debug_resume_pc[i].wget);
            end
            return pending;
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

    `ifdef SCOOOTER_DEBUG
        rule drive_debug_control;
            Vector#(NUM_THREADS, Bool) step = ?;
            Vector#(NUM_THREADS, Bool) ebreakm = ?;
            for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1) begin
                step[i] = rg_debug_step_active[i];
                ebreakm[i] = unpack(be.debug_dcsr[i][15]); // dcsr.ebreakm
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
            rule manage_debug_hart if(!rg_debug_capture_pending[i] && (!rg_debug_halted[i] || !f_debug_request[i].notEmpty));
                Bool next_pending = rg_debug_halt_pending[i];
                Bool next_halted = rg_debug_halted[i];
                Bool next_step_active = rg_debug_step_active[i];

                if(w_debug_ack_havereset[i]) begin
                    rg_debug_havereset[i] <= False;
                end

                if(be.debug_events[i] matches tagged Valid .debug_event) begin
                    next_pending = True;
                    next_step_active = False;
                    rg_debug_entry_recorded[i] <= True;
                    be.debug_enter(fromInteger(i), debug_event.dpc, debug_event.cause);
                end
                else if(!rg_debug_halted[i] && w_debug_halt_request[i]) begin
                    next_pending = True;
                    next_step_active = False;
                    rg_debug_entry_recorded[i] <= False;
                end
                if(rg_debug_halt_pending[i] && be.debug_hart_quiescent(fromInteger(i)) && ec.memory_quiescent) begin
                    next_pending = False;
                    rg_debug_capture_pending[i] <= True;
                end
                if(rg_debug_halted[i] && w_debug_resume_request[i] && !w_debug_halt_request[i]) begin
                    next_pending = False;
                    next_halted = False;
                    next_step_active = unpack(be.debug_dcsr[i][2]); // dcsr.step
                    w_debug_resume_pc[i].wset(truncateLSB(be.debug_dpc[i]));
                end

                rg_debug_halt_pending[i] <= next_pending;
                rg_debug_halted[i] <= next_halted;
                rg_debug_step_active[i] <= next_step_active;
            endrule

            rule capture_debug_pc if(rg_debug_capture_pending[i]);
                rg_debug_capture_pending[i] <= False;
                rg_debug_halted[i] <= True;
                if(w_debug_ack_havereset[i]) begin
                    rg_debug_havereset[i] <= False;
                end
                if(!rg_debug_entry_recorded[i]) begin
                    // Internal PCs omit the two fixed alignment bits; dpc stores a byte address.
                    be.debug_enter(fromInteger(i), {be.debug_pc[i], 2'b00}, 3); // dcsr.cause=3: halt request
                end
                rg_debug_entry_recorded[i] <= False;
            endrule
        end

        for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1) begin
            rule process_debug_request if(rg_debug_halted[i]);
                let request = f_debug_request[i].first;
                f_debug_request[i].deq;
                DebugResponse response = DebugResponse { data: 0, supported: False };

                // RISC-V abstract register numbers 0x1000+xN select integer register xN.
                if(request.regno >= 16'h1000 && request.regno <= 16'h101f) begin
                    if(request.write) begin
                        be.debug_write_register(fromInteger(i), truncate(request.regno), request.data);
                        response = DebugResponse { data: 0, supported: True };
                    end
                    else begin
                        let data <- be.debug_read_register(fromInteger(i), truncate(request.regno));
                        response = DebugResponse { data: data, supported: True };
                    end
                end
                // Values below 0x1000 directly encode the 12-bit CSR address.
                else if(request.regno <= 16'h0fff) begin
                    if(request.write) begin
                        if(be.debug_write_csr_supported(fromInteger(i), truncate(request.regno))) begin
                            be.debug_write_csr(fromInteger(i), truncate(request.regno), request.data);
                            response = DebugResponse { data: 0, supported: True };
                        end
                    end
                    else if(be.debug_read_csr(fromInteger(i), truncate(request.regno)) matches tagged Valid .data) begin
                        response = DebugResponse { data: data, supported: True };
                    end
                end
                f_debug_response[i].enq(response);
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

    `ifdef SCOOOTER_DEBUG
        Vector#(NUM_THREADS, DebugHartIFC) debug_hart_ports;
        for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1) begin
            debug_hart_ports[i] = interface DebugHartIFC;
            method haltreq = w_debug_halt_request[i]._write;
            method resumereq = w_debug_resume_request[i]._write;
            method ackhavereset = w_debug_ack_havereset[i]._write;

            method halted = rg_debug_halted[i];
            method running = !rg_debug_halted[i];
            method havereset = rg_debug_havereset[i];
            interface Server abstract;
                interface request = toPut(f_debug_request[i]);
                interface response = toGet(f_debug_response[i]);
            endinterface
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

    `ifdef SCOOOTER_DEBUG
        interface debug_harts = debug_hart_ports;
    `endif

endmodule

endpackage
