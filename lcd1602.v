// ============================================================================
//  lcd1602.v  -  Driver LCD 1602A (HD44780) en modo 4 bits, solo escritura
//  RW de la LCD debe ir a GND. Refresca las 2 lineas continuamente.
//  line1/line2: 16 caracteres ASCII, el caracter 0 (izquierda) es [127:120].
//  lcd_d[0]=D4, lcd_d[1]=D5, lcd_d[2]=D6, lcd_d[3]=D7
// ============================================================================
module lcd1602 #(
    parameter CLK_HZ = 50_000_000
)(
    input  wire         clk,
    input  wire         rst,
    input  wire [127:0] line1,
    input  wire [127:0] line2,
    output reg          lcd_rs,
    output reg          lcd_e,
    output reg  [3:0]   lcd_d
);
    // ---------------- Base de tiempo de 1 us ----------------
    localparam CYC_US = CLK_HZ/1_000_000;
    reg [7:0] cyc;
    wire tick = (cyc == CYC_US-1);
    always @(posedge clk) begin
        if (rst || tick) cyc <= 8'd0;
        else             cyc <= cyc + 8'd1;
    end

    // ---------------- Secuencia de bytes ----------------
    // seq 0..3  : inicializacion (solo nibble alto)
    // seq 4..7  : 0x28, 0x0C, 0x06, 0x01
    // seq 8     : direccion 0x80 (linea 1)
    // seq 9..24 : 16 caracteres de linea 1
    // seq 25    : direccion 0xC0 (linea 2)
    // seq 26..41: 16 caracteres de linea 2 (luego vuelve a seq 8)
    reg [5:0] seq;

    wire [4:0] ci = seq - 6'd9;
    wire [4:0] cj = seq - 6'd26;

    reg        n_rs, n_nib;
    reg [7:0]  n_byte;
    reg [15:0] n_post;     // espera posterior en us

    always @* begin
        n_rs   = 1'b0;
        n_nib  = 1'b0;
        n_byte = 8'h00;
        n_post = 16'd50;
        case (seq)
            6'd0: begin n_byte = 8'h30; n_nib = 1'b1; n_post = 16'd5000; end
            6'd1: begin n_byte = 8'h30; n_nib = 1'b1; n_post = 16'd200;  end
            6'd2: begin n_byte = 8'h30; n_nib = 1'b1; n_post = 16'd200;  end
            6'd3: begin n_byte = 8'h20; n_nib = 1'b1; n_post = 16'd200;  end
            6'd4: n_byte = 8'h28;   // 4 bits, 2 lineas, 5x8
            6'd5: n_byte = 8'h0C;   // display ON, cursor OFF
            6'd6: n_byte = 8'h06;   // incremento automatico
            6'd7: begin n_byte = 8'h01; n_post = 16'd2000; end  // clear
            6'd8: n_byte = 8'h80;
            6'd25: n_byte = 8'hC0;
            default: begin
                if (seq <= 6'd24) begin
                    n_rs   = 1'b1;
                    n_byte = line1[{~ci[3:0], 3'b000} +: 8];
                end else begin
                    n_rs   = 1'b1;
                    n_byte = line2[{~cj[3:0], 3'b000} +: 8];
                end
            end
        endcase
    end

    // ---------------- Maquina de estados ----------------
    localparam S_PWR  = 4'd0,  S_LOAD = 4'd1,  S_HI  = 4'd2,  S_E1  = 4'd3,
               S_E0   = 4'd4,  S_AHI  = 4'd5,  S_LO  = 4'd6,  S_E1B = 4'd7,
               S_E0B  = 4'd8,  S_NEXT = 4'd9,  S_WAIT = 4'd10;

    reg [3:0]  st, ret;
    reg [15:0] waitleft;
    reg        cur_rs, cur_nib;
    reg [7:0]  cur_byte;
    reg [15:0] cur_post;

    always @(posedge clk) begin
        if (rst) begin
            st       <= S_PWR;
            ret      <= S_PWR;
            seq      <= 6'd0;
            lcd_rs   <= 1'b0;
            lcd_e    <= 1'b0;
            lcd_d    <= 4'd0;
            waitleft <= 16'd50000;   // 50 ms de espera inicial
            cur_rs   <= 1'b0;
            cur_nib  <= 1'b0;
            cur_byte <= 8'd0;
            cur_post <= 16'd50;
        end else begin
            case (st)
                S_PWR: begin
                    if (tick) begin
                        if (waitleft == 16'd0) st <= S_LOAD;
                        else waitleft <= waitleft - 16'd1;
                    end
                end

                S_WAIT: begin
                    if (tick) begin
                        if (waitleft == 16'd0) st <= ret;
                        else waitleft <= waitleft - 16'd1;
                    end
                end

                S_LOAD: begin
                    cur_rs   <= n_rs;
                    cur_byte <= n_byte;
                    cur_nib  <= n_nib;
                    cur_post <= n_post;
                    st       <= S_HI;
                end

                // ---- nibble alto ----
                S_HI: begin
                    lcd_rs <= cur_rs;
                    lcd_d  <= cur_byte[7:4];
                    lcd_e  <= 1'b0;
                    waitleft <= 16'd1; ret <= S_E1; st <= S_WAIT;
                end
                S_E1: begin
                    lcd_e <= 1'b1;
                    waitleft <= 16'd1; ret <= S_E0; st <= S_WAIT;
                end
                S_E0: begin
                    lcd_e <= 1'b0;
                    waitleft <= 16'd1; ret <= S_AHI; st <= S_WAIT;
                end
                S_AHI: begin
                    if (cur_nib) begin
                        waitleft <= cur_post; ret <= S_NEXT; st <= S_WAIT;
                    end else begin
                        st <= S_LO;
                    end
                end

                // ---- nibble bajo ----
                S_LO: begin
                    lcd_d <= cur_byte[3:0];
                    waitleft <= 16'd1; ret <= S_E1B; st <= S_WAIT;
                end
                S_E1B: begin
                    lcd_e <= 1'b1;
                    waitleft <= 16'd1; ret <= S_E0B; st <= S_WAIT;
                end
                S_E0B: begin
                    lcd_e <= 1'b0;
                    waitleft <= cur_post; ret <= S_NEXT; st <= S_WAIT;
                end

                S_NEXT: begin
                    seq <= (seq == 6'd41) ? 6'd8 : seq + 6'd1;
                    st  <= S_LOAD;
                end

                default: st <= S_PWR;
            endcase
        end
    end
endmodule
