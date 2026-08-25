package CSRFile;

/*
  This is the CSR register file.
*/

import Ehr::*;
import Vector::*;
import Interfaces::*;
import Types::*;
import Inst_Types::*;
import GetPut::*;
import ClientServer::*;
import FIFO::*;
import SpecialFIFOs::*;
import Debug::*;
import ArianeEhr::*;

module mkCSRFile(CsrFileIFC) provisos (
    Log#(NUM_CPU, cpu_idx_t), // since each CPU has its own state, we need an ID type to select the core
    Log#(NUM_THREADS, thread_idx_t) // since each HART has its own state, we need an ID type to select the HART per core
);

    // select latch or flip-flop based implementation
    let ehrModal = (valueOf(REGCSR_LATCH_BASED) == 0 ? mkEhr : mkArianeEhr);

    // register implementations
    // one port for software updates, one for hardware updates to the contents
    Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) mcause <- replicateM(ehrModal(0));
    Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) mie <- replicateM(ehrModal(0));
    Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) misa <- replicateM(ehrModal( { 2'h1, 'b1000100000001 } )); //upper two bits: 32 Bit XLEN, lower bits: ISA ext in alphabetic
    Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) mtvec <- replicateM(ehrModal(0));
    Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) mepc <- replicateM(ehrModal(0));
    Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) mstatus <- replicateM(ehrModal( (3<<11)|(1<<7) ));
    Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) mscratch <- replicateM(ehrModal(0));
    Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) mtval <- replicateM(ehrModal(0));
    Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) mhartid <- replicateM(ehrModal(?));

    `ifdef SCOOOTER_DEBUG
        // dcsr reset: xdebugver=4, prv=M, and all writable control fields clear.
        Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) dcsr <- replicateM(ehrModal(32'h40000003));
        Vector#(NUM_THREADS, Ehr#(2, Bit#(XLEN))) dpc  <- replicateM(ehrModal(0));
    `endif

    // buffer for read responses
    Reg#(Maybe#(Bit#(XLEN))) read_resp <- mkRegU();

    // select correct CSR via index for rd and wr
    // return Invalid if not available
    function Maybe#(Ehr#(2, Bit#(XLEN))) get_csr_rd(Bit#(12) addr, UInt#(thread_idx_t) thread_id);
        return case (addr)
            'h342: tagged Valid mcause[thread_id];
            'h301: tagged Valid misa[thread_id];
            'h304: tagged Valid mie[thread_id];
            'h305: tagged Valid mtvec[thread_id];
            'h341: tagged Valid mepc[thread_id];
            'h340: tagged Valid mscratch[thread_id];
            'h300: tagged Valid mstatus[thread_id];
            'h343: tagged Valid mtval[thread_id];
            'hf14: tagged Valid mhartid[thread_id];
            default: tagged Invalid;
        endcase;
    endfunction
    function Maybe#(Ehr#(2, Bit#(XLEN))) get_csr_wr(Bit#(12) addr, UInt#(thread_idx_t) thread_id);
        return case (addr)
            'h304: tagged Valid mie[thread_id];
            'h305: tagged Valid mtvec[thread_id];
            'h341: tagged Valid mepc[thread_id];
            'h300: tagged Valid mstatus[thread_id];
            'h340: tagged Valid mscratch[thread_id];
            'h343: tagged Valid mtval[thread_id];
            'h342: tagged Valid mcause[thread_id];
            default: tagged Invalid;
        endcase;
    endfunction

    function Bit#(XLEN) mstatus_write_value(Bit#(XLEN) value);
        Bit#(XLEN) updated = 0;
        updated[12:11] = 2'b11; // MPP is fixed to M-mode
        updated[7] = 1;         // MPIE is fixed to one for direct CSR writes
        updated[3] = value[3];  // MIE is the only directly writable field
        return updated;
    endfunction

    function Bit#(XLEN) mie_write_value(Bit#(XLEN) value);
        Bit#(XLEN) updated = 0;
        updated[11] = value[11]; // MEIE
        updated[7]  = value[7];  // MTIE
        updated[3]  = value[3];  // MSIE
        return updated;
    endfunction

    function Bit#(XLEN) aligned_pc_write_value(Bit#(XLEN) value);
        // SCOoOTER has no compressed instructions, so architectural PCs are four-byte aligned.
        return {value[valueOf(XLEN) - 1 : 2], 2'b00};
    endfunction

    `ifdef SCOOOTER_DEBUG
    function Maybe#(Ehr#(2, Bit#(XLEN))) get_debug_csr_rd(Bit#(12) addr, UInt#(thread_idx_t) thread_id);
        return case (addr)
            'h7b0: tagged Valid dcsr[thread_id]; // dcsr
            'h7b1: tagged Valid dpc[thread_id];  // dpc
            default: get_csr_rd(addr, thread_id);
        endcase;
    endfunction

    function Maybe#(Ehr#(2, Bit#(XLEN))) get_debug_csr_wr(Bit#(12) addr, UInt#(thread_idx_t) thread_id);
        return case (addr)
            'h7b0: tagged Valid dcsr[thread_id]; // dcsr
            'h7b1: tagged Valid dpc[thread_id];  // dpc
            default: get_csr_wr(addr, thread_id);
        endcase;
    endfunction

    function Bit#(XLEN) dcsr_write_value(Bit#(XLEN) current, Bit#(XLEN) value);
        Bit#(XLEN) updated = current;
        updated[15] = value[15]; // ebreakm
        updated[13] = 0;         // ebreaks: S-mode is not implemented
        updated[12] = 0;         // ebreaku: U-mode is not implemented
        updated[2]  = value[2];  // step
        updated[1:0] = 2'b11;    // SCOoOTER only implements M-mode
        return updated;
    endfunction

    function Bit#(XLEN) dpc_write_value(Bit#(XLEN) value);
        return aligned_pc_write_value(value);
    endfunction
    `endif

    // read implementation
    interface Server read;
        interface Put request;
            method Action put(CsrRead req);
                // test if ehr exists and return value if it does
                // trap if it does not
                let ehr_maybe = get_csr_rd(req.addr, req.thread_id);
                if (ehr_maybe matches tagged Valid .r) begin
                    read_resp <= (tagged Valid r[0]);
                    dbg_print(CSRFile, $format("reading %x from %x", r[0], req.addr));
                end else
                    read_resp <= (tagged Invalid);
            endmethod
        endinterface
        interface Get response;
            method ActionValue#(Maybe#(Bit#(XLEN))) get();
                return read_resp;
            endmethod
        endinterface
    endinterface

    // write implementation
    interface Put write;
        method Action put(CsrWrite request);
            let ehr_maybe = get_csr_wr(request.addr, request.thread_id);
                if (ehr_maybe matches tagged Valid .r) begin
                
                    let current_value = r[0];

                    // do not write to disallowed fields
                    Bit#(XLEN) wr_data = case (request.addr)
                        'h300: mstatus_write_value(request.data);    // mstatus
                        'h304: mie_write_value(request.data);        // mie
                        'h341: aligned_pc_write_value(request.data); // mepc
                        default: request.data;
                    endcase;

                    r[0] <= wr_data;
                    dbg_print(CSRFile, $format("writing %x to %x", request.data, request.addr));
                end
        endmethod
    endinterface

    // output current trap vector and return address to commit
    method Vector#(NUM_THREADS, Tuple2#(Bit#(XLEN), Bit#(XLEN))) trap_vectors(); 
        Vector#(NUM_THREADS, Tuple2#(Bit#(XLEN), Bit#(XLEN))) out;
        for (Integer i = 0; i < valueOf(NUM_THREADS); i=i+1)
            out[i] = tuple2(mtvec[i][0], mepc[i][0]);
        return out;
    endmethod
    
    // output current interrupt bits to commit
    method Vector#(NUM_THREADS, Bit#(3)) ext_interrupt_mask();
        Vector#(NUM_THREADS, Bit#(3)) out;
        for (Integer i = 0; i < valueOf(NUM_THREADS); i=i+1)
            out[i] = {mie[i][0][3], mie[i][0][7], mie[i][0][11]};
        return out;
    endmethod

    // input from commit if trap was taken - update related registers
    method Action write_int_data(Vector#(NUM_THREADS, Maybe#(TrapDescription)) in);
        for (Integer i = 0; i < valueOf(NUM_THREADS); i=i+1)
            if (in[i] matches tagged Valid .v) begin
                mcause[i][1] <= v.cause;
                mepc[i][1] <= {v.pc, 2'b00};
                // we do not provide MTVAL feature, therefore it is set to 0
                // we still need this reg to avoid fault loops
                if (unpack(truncate(v.cause)) == MISALIGNED_LOAD || unpack(truncate(v.cause)) == AMO_ST_MISALIGNED) mtval[i][1] <= v.val;

                let mstatus_loc = mstatus[i][1];
                // save old interrupt ena
                mstatus_loc[7] = mstatus_loc[3];
                mstatus_loc[3] = 0;
                mstatus_loc[12:11] = 3;
                mstatus[i][1] <= mstatus_loc;
            end
    endmethod

    // get HART id for reg files from outside world
    method Action hart_id(Bit#(TLog#(TMul#(NUM_CPU, NUM_THREADS))) in);
        for (Integer i = 0; i < valueOf(NUM_THREADS); i=i+1)
            mhartid[i][1] <= extend(in) + fromInteger(i);
    endmethod

    `ifdef SCOOOTER_DEBUG
    method Maybe#(Bit#(XLEN)) debug_read(UInt#(thread_idx_t) thread_id, Bit#(12) addr);
        let ehr_maybe = get_debug_csr_rd(addr, thread_id);
        if(ehr_maybe matches tagged Valid .r) begin
            return tagged Valid r[0];
        end
        else begin
            return tagged Invalid;
        end
    endmethod
    method Bool debug_write_supported(UInt#(thread_idx_t) thread_id, Bit#(12) addr);
        return isValid(get_debug_csr_wr(addr, thread_id));
    endmethod
    method Action debug_write(UInt#(thread_idx_t) thread_id, Bit#(12) addr, Bit#(XLEN) value);
        let ehr_maybe = get_debug_csr_wr(addr, thread_id);
        if(ehr_maybe matches tagged Valid .r) begin
            Bit#(XLEN) write_data = case(addr)
                'h300: mstatus_write_value(value);    // mstatus
                'h304: mie_write_value(value);        // mie
                'h341: aligned_pc_write_value(value); // mepc
                'h7b0: dcsr_write_value(r[0], value);  // dcsr
                'h7b1: dpc_write_value(value);         // dpc
                default: value;
            endcase;
            r[0] <= write_data;
        end
    endmethod

    method Vector#(NUM_THREADS, Bit#(XLEN)) debug_dpc;
        Vector#(NUM_THREADS, Bit#(XLEN)) value = ?;
        for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1)
            value[i] = dpc[i][0];
        return value;
    endmethod
    method Vector#(NUM_THREADS, Bit#(XLEN)) debug_dcsr;
        Vector#(NUM_THREADS, Bit#(XLEN)) value = ?;
        for(Integer i = 0; i < valueOf(NUM_THREADS); i = i + 1)
            value[i] = dcsr[i][0];
        return value;
    endmethod
    method Action debug_enter(UInt#(thread_idx_t) thread_id, Bit#(XLEN) pc, Bit#(3) cause);
        dpc[thread_id][1] <= dpc_write_value(pc);
        let dcsr_value = dcsr[thread_id][1];
        dcsr_value[8:6] = zeroExtend(cause); // dcsr.cause
        dcsr[thread_id][1] <= dcsr_value;
    endmethod
    `endif


endmodule

endpackage
