// ============================================================================
//  buzzer_ctrl.v  -  Patrones de sonido
//  trig (pulso) + mode:  1 = pitido corto (tecla)
//                        2 = OK (dos pitidos)
//                        3 = error (pitido largo)
//  alarm (nivel) = sirena intermitente mientras este en 1
//  ACTIVE_LOW=1 -> el modulo suena con nivel bajo
//  PASSIVE=1    -> genera tono de 2 kHz (buzzer pasivo); 0 = nivel fijo (activo)
// ============================================================================
module buzzer_ctrl #(
    parameter CLK_HZ     = 50_000_000,
    parameter ACTIVE_LOW = 0,
    parameter PASSIVE    = 0
)(
    input  wire       clk,
    input  wire       rst,
    input  wire       trig,
    input  wire [1:0] mode,
    input  wire       alarm,     // 1 = alarma continua (intermitente 2 Hz)
    output wire       buzz
);
    // ---- Tick de 1 ms ----
    reg [15:0] mscnt;
    wire ms = (mscnt == CLK_HZ/1000 - 1);
    always @(posedge clk) begin
        if (rst || ms) mscnt <= 16'd0;
        else           mscnt <= mscnt + 16'd1;
    end

    // ---- Intermitente de alarma (250 ms on / 250 ms off) ----
    reg [8:0] alc;
    reg       altog;
    always @(posedge clk) begin
        if (rst) begin alc <= 9'd0; altog <= 1'b0; end
        else if (ms) begin
            if (alc == 9'd249) begin alc <= 9'd0; altog <= ~altog; end
            else alc <= alc + 9'd1;
        end
    end

    // ---- Tono 2 kHz ----
    reg [14:0] tc;
    reg        tone;
    always @(posedge clk) begin
        if (tc == CLK_HZ/4000 - 1) begin tc <= 15'd0; tone <= ~tone; end
        else tc <= tc + 15'd1;
    end

    // ---- Secuenciador ----
    reg        on, run;
    reg [1:0]  seg, m;
    reg [9:0]  t;

    always @(posedge clk) begin
        if (rst) begin
            on <= 1'b0; run <= 1'b0; seg <= 2'd0; m <= 2'd0; t <= 10'd0;
        end else if (trig && mode != 2'd0) begin
            run <= 1'b1; seg <= 2'd0; m <= mode; on <= 1'b1;
            case (mode)
                2'd1:    t <= 10'd60;
                2'd2:    t <= 10'd120;
                default: t <= 10'd500;
            endcase
        end else if (run && ms) begin
            if (t != 10'd0) t <= t - 10'd1;
            else begin
                case (seg)
                    2'd0: begin
                        if (m == 2'd2) begin seg <= 2'd1; on <= 1'b0; t <= 10'd80; end
                        else begin run <= 1'b0; on <= 1'b0; end
                    end
                    2'd1: begin seg <= 2'd2; on <= 1'b1; t <= 10'd120; end
                    default: begin run <= 1'b0; on <= 1'b0; end
                endcase
            end
        end
    end

    wire snd = on | (alarm & altog);
    wire raw = snd & (PASSIVE ? tone : 1'b1);
    assign buzz = ACTIVE_LOW ? ~raw : raw;
endmodule
