// ============================================================================
//  rc522_reader.v  -  Lector RFID RC522 por SPI (lee el UID de 4 bytes)
//  Contiene: spi_reg (transaccion SPI de registro) + rc522_reader (secuencia)
//  Entrega card_valid (pulso de 1 ciclo) y uid[31:0] cuando lee una tarjeta.
//  Nota: una tarjeta que se queda en el campo se lee UNA sola vez; hay que
//  retirarla y volver a acercarla para otra lectura.
// ============================================================================

// ---------------------------------------------------------------------------
//  Transaccion SPI (modo 0, MSB primero, 1 MHz): 1 byte direccion + 1 byte dato
// ---------------------------------------------------------------------------
module spi_reg (
    input  wire       clk,
    input  wire       rst,
    input  wire       start,
    input  wire       rw,         // 1 = lectura, 0 = escritura
    input  wire [5:0] addr,
    input  wire [7:0] wdata,
    output reg  [7:0] rdata,
    output reg        done,
    output reg        sck,
    output reg        mosi,
    input  wire       miso,
    output reg        cs_n
);
    localparam HALF = 25;                     // 50 MHz / (2*25) = 1 MHz
    localparam S_IDLE = 3'd0, S_LOW = 3'd1, S_HIGH = 3'd2, S_END = 3'd3, S_GAP = 3'd4;

    reg [2:0]  state;
    reg [15:0] tx, rx;
    reg [5:0]  cnt;
    reg [3:0]  bitcnt;

    always @(posedge clk) begin
        if (rst) begin
            state <= S_IDLE; sck <= 1'b0; mosi <= 1'b0; cs_n <= 1'b1;
            done <= 1'b0; rdata <= 8'd0; cnt <= 6'd0; bitcnt <= 4'd0;
            tx <= 16'd0; rx <= 16'd0;
        end else begin
            done <= 1'b0;
            case (state)
                S_IDLE: begin
                    sck  <= 1'b0;
                    cs_n <= 1'b1;
                    if (start) begin
                        tx     <= {rw, addr, 1'b0, wdata};
                        mosi   <= rw;
                        cs_n   <= 1'b0;
                        cnt    <= 6'd0;
                        bitcnt <= 4'd0;
                        state  <= S_LOW;
                    end
                end
                S_LOW: begin                     // SCK en bajo, MOSI estable
                    if (cnt == HALF-1) begin
                        cnt   <= 6'd0;
                        sck   <= 1'b1;
                        rx    <= {rx[14:0], miso};   // muestreo en flanco de subida
                        state <= S_HIGH;
                    end else cnt <= cnt + 6'd1;
                end
                S_HIGH: begin
                    if (cnt == HALF-1) begin
                        cnt <= 6'd0;
                        sck <= 1'b0;
                        if (bitcnt == 4'd15) begin
                            state <= S_END;
                        end else begin
                            bitcnt <= bitcnt + 4'd1;
                            tx     <= {tx[14:0], 1'b0};
                            mosi   <= tx[14];
                            state  <= S_LOW;
                        end
                    end else cnt <= cnt + 6'd1;
                end
                S_END: begin
                    if (cnt == HALF-1) begin
                        cnt   <= 6'd0;
                        cs_n  <= 1'b1;
                        rdata <= rx[7:0];
                        state <= S_GAP;
                    end else cnt <= cnt + 6'd1;
                end
                S_GAP: begin                     // CS en alto ~500 ns entre transacciones
                    if (cnt == HALF-1) begin
                        cnt   <= 6'd0;
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end else cnt <= cnt + 6'd1;
                end
                default: state <= S_IDLE;
            endcase
        end
    end
endmodule

// ---------------------------------------------------------------------------
//  Secuencia del RC522: init -> REQA -> anticolision -> UID
// ---------------------------------------------------------------------------
module rc522_reader #(
    parameter CLK_HZ = 50_000_000
)(
    input  wire        clk,
    input  wire        rst,
    output wire        rc_sck,
    output wire        rc_mosi,
    input  wire        rc_miso,
    output wire        rc_cs_n,
    output reg         card_valid,
    output reg  [31:0] uid,
    output reg  [7:0]  ver,    // VersionReg: 0x91/0x92 = el RC522 responde por SPI
    output reg  [3:0]  seen    // veces que se detecto una tarjeta (ATQA recibido)
);
    // Registros del RC522
    localparam [5:0] CommandReg    = 6'h01,
                     ComIrqReg     = 6'h04,
                     ErrorReg      = 6'h06,
                     FIFODataReg   = 6'h09,
                     FIFOLevelReg  = 6'h0A,
                     BitFramingReg = 6'h0D,
                     CollReg       = 6'h0E,
                     ModeReg       = 6'h11,
                     TxControlReg  = 6'h14,
                     TxASKReg      = 6'h15,
                     RFCfgReg      = 6'h26,
                     TModeReg      = 6'h2A,
                     TPrescalerReg = 6'h2B,
                     TReloadRegH   = 6'h2C,
                     TReloadRegL   = 6'h2D;

    localparam T_PWR  = CLK_HZ/10;   // 100 ms espera al encender
    localparam T_RST  = CLK_HZ/20;   //  50 ms tras soft-reset
    localparam T_POLL = CLK_HZ/10;   // 100 ms entre intentos de lectura

    // ---- SPI ----
    reg        start, op_rw;
    reg  [5:0] op_addr;
    reg  [7:0] op_wdata;
    wire [7:0] rdata;
    wire       done;

    spi_reg u_spi (
        .clk(clk), .rst(rst),
        .start(start), .rw(op_rw), .addr(op_addr), .wdata(op_wdata),
        .rdata(rdata), .done(done),
        .sck(rc_sck), .mosi(rc_mosi), .miso(rc_miso), .cs_n(rc_cs_n)
    );

    // ---- Estados ----
    localparam [6:0]
        S_PWR = 7'd0,  S_RST = 7'd1,  S_RSTW = 7'd2,
        S_I1  = 7'd3,  S_I2  = 7'd4,  S_I3   = 7'd5,  S_I4 = 7'd6,
        S_I5  = 7'd7,  S_I6  = 7'd8,  S_I7   = 7'd9,  S_ANT = 7'd10,
        S_IDLE= 7'd11,
        S_Q1  = 7'd12, S_Q2  = 7'd13, S_Q3   = 7'd14, S_Q4 = 7'd15,
        S_Q5  = 7'd16, S_Q6  = 7'd17, S_Q7   = 7'd18, S_Q8 = 7'd19,
        S_A1  = 7'd20, S_A2  = 7'd21, S_A3   = 7'd22, S_A4 = 7'd23,
        S_A5  = 7'd24, S_A6  = 7'd25, S_A7   = 7'd26, S_A8 = 7'd27,
        S_PP  = 7'd28, S_PPC = 7'd29, S_ER   = 7'd30, S_ERC = 7'd31,
        S_LV  = 7'd32, S_LVC = 7'd33, S_F    = 7'd34, S_FC  = 7'd35,
        S_CHK = 7'd36, S_EXEC= 7'd37,
        S_VER = 7'd38, S_VERC = 7'd39;

    reg [6:0]  st, nxt;
    reg [23:0] dly;
    reg [11:0] pollcnt;
    reg        phase;          // 0 = REQA, 1 = anticolision
    reg [2:0]  cnt;
    reg [39:0] sh;             // 4 bytes UID + BCC

    // ---- Tareas auxiliares: lanzan una transaccion y esperan en S_EXEC ----
    task do_wr;
        input [5:0] a;
        input [7:0] d;
        input [6:0] n;
        begin
            op_rw <= 1'b0; op_addr <= a; op_wdata <= d;
            start <= 1'b1; nxt <= n; st <= S_EXEC;
        end
    endtask

    task do_rd;
        input [5:0] a;
        input [6:0] n;
        begin
            op_rw <= 1'b1; op_addr <= a; op_wdata <= 8'h00;
            start <= 1'b1; nxt <= n; st <= S_EXEC;
        end
    endtask

    always @(posedge clk) begin
        card_valid <= 1'b0;
        start      <= 1'b0;
        if (rst) begin
            st <= S_PWR; nxt <= S_PWR; dly <= 24'd0; pollcnt <= 12'd0;
            phase <= 1'b0; cnt <= 3'd0; sh <= 40'd0; uid <= 32'd0; ver <= 8'd0; seen <= 4'd0;
            op_rw <= 1'b0; op_addr <= 6'd0; op_wdata <= 8'd0;
        end else begin
            case (st)
                // ---------- Arranque e inicializacion ----------
                S_PWR:  if (dly == T_PWR) begin dly <= 24'd0; st <= S_RST; end
                        else dly <= dly + 24'd1;
                S_RST:  begin dly <= 24'd0; do_wr(CommandReg, 8'h0F, S_RSTW); end  // soft reset
                S_RSTW: if (dly == T_RST) begin dly <= 24'd0; st <= S_I1; end
                        else dly <= dly + 24'd1;

                S_I1:  do_wr(TModeReg,      8'h80, S_I2);   // TAuto
                S_I2:  do_wr(TPrescalerReg, 8'hA9, S_I3);
                S_I3:  do_wr(TReloadRegH,   8'h03, S_I4);
                S_I4:  do_wr(TReloadRegL,   8'hE8, S_I5);   // timeout ~25 ms
                S_I5:  do_wr(TxASKReg,      8'h40, S_I6);   // 100% ASK
                S_I6:  do_wr(ModeReg,       8'h3D, S_I7);   // CRC 0x6363
                S_I7:  do_wr(RFCfgReg,      8'h70, S_ANT);  // ganancia maxima
                S_ANT: do_wr(TxControlReg,  8'h83, S_VER);  // antena ON
                S_VER: do_rd(6'h37, S_VERC);                // lee VersionReg (diagnostico)
                S_VERC: begin ver <= rdata; st <= S_IDLE; end

                // ---------- Espera entre intentos ----------
                S_IDLE: begin
                    phase <= 1'b0;
                    if (dly == T_POLL) begin dly <= 24'd0; st <= S_Q1; end
                    else dly <= dly + 24'd1;
                end

                // ---------- REQA (0x26, 7 bits) ----------
                S_Q1: do_wr(BitFramingReg, 8'h07, S_Q2);
                S_Q2: do_wr(CollReg,       8'h00, S_Q3);
                S_Q3: do_wr(CommandReg,    8'h00, S_Q4);    // Idle
                S_Q4: do_wr(ComIrqReg,     8'h7F, S_Q5);    // limpia IRQ
                S_Q5: do_wr(FIFOLevelReg,  8'h80, S_Q6);    // vacia FIFO
                S_Q6: do_wr(FIFODataReg,   8'h26, S_Q7);    // REQA
                S_Q7: do_wr(CommandReg,    8'h0C, S_Q8);    // Transceive
                S_Q8: begin pollcnt <= 12'd0; do_wr(BitFramingReg, 8'h87, S_PP); end

                // ---------- Anticolision (0x93 0x20) ----------
                S_A1: do_wr(BitFramingReg, 8'h00, S_A2);
                S_A2: do_wr(CommandReg,    8'h00, S_A3);
                S_A3: do_wr(ComIrqReg,     8'h7F, S_A4);
                S_A4: do_wr(FIFOLevelReg,  8'h80, S_A5);
                S_A5: do_wr(FIFODataReg,   8'h93, S_A6);
                S_A6: do_wr(FIFODataReg,   8'h20, S_A7);
                S_A7: do_wr(CommandReg,    8'h0C, S_A8);
                S_A8: begin pollcnt <= 12'd0; do_wr(BitFramingReg, 8'h80, S_PP); end

                // ---------- Espera de respuesta (comun) ----------
                S_PP:  begin pollcnt <= pollcnt + 12'd1; do_rd(ComIrqReg, S_PPC); end
                S_PPC: begin
                    if (rdata & 8'h30)                          st <= S_ER;    // RxIRq / IdleIRq
                    else if ((rdata & 8'h01) || pollcnt == 12'd4000) st <= S_IDLE; // timeout: sin tarjeta
                    else                                        st <= S_PP;
                end
                S_ER:  do_rd(ErrorReg, S_ERC);
                S_ERC: begin
                    if (rdata & 8'h13) st <= S_IDLE;            // error de buffer/paridad/protocolo
                    else               st <= S_LV;
                end
                S_LV:  do_rd(FIFOLevelReg, S_LVC);
                S_LVC: begin
                    if (!phase) begin
                        if (rdata[6:0] == 7'd2) begin phase <= 1'b1; seen <= seen + 4'd1; st <= S_A1; end  // ATQA recibido
                        else st <= S_IDLE;
                    end else begin
                        if (rdata[6:0] == 7'd5) begin cnt <= 3'd0; st <= S_F; end     // 4 UID + BCC
                        else st <= S_IDLE;
                    end
                end

                // ---------- Lectura del FIFO (5 bytes) ----------
                S_F:  do_rd(FIFODataReg, S_FC);
                S_FC: begin
                    sh <= {sh[31:0], rdata};
                    if (cnt == 3'd4) st <= S_CHK;
                    else begin cnt <= cnt + 3'd1; st <= S_F; end
                end
                S_CHK: begin
                    if ((sh[39:32] ^ sh[31:24] ^ sh[23:16] ^ sh[15:8]) == sh[7:0]) begin
                        uid        <= sh[39:8];
                        card_valid <= 1'b1;
                    end
                    st <= S_IDLE;
                end

                // ---------- Espera fin de transaccion SPI ----------
                S_EXEC: if (done) st <= nxt;

                default: st <= S_PWR;
            endcase
        end
    end
endmodule
