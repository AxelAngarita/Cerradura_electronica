// ============================================================================
//  keypad4x4.v  -  Escaner de teclado matricial 4x4 con antirrebote
//  row: salida activa en BAJO (una fila a la vez). col: entrada activa en BAJO.
//  Distribucion:   1 2 3 A
//                  4 5 6 B
//                  7 8 9 C
//                  * 0 # D
//  Entrega key (ASCII) + key_valid (pulso de 1 ciclo) por cada pulsacion.
// ============================================================================
module keypad4x4 #(
    parameter CLK_HZ = 50_000_000
)(
    input  wire       clk,
    input  wire       rst,
    output reg  [3:0] row,        // 0 = fila activa
    input  wire [3:0] col,        // 0 = tecla detectada
    output reg  [7:0] key,
    output reg        key_valid
);
    localparam TICK = CLK_HZ/1000 - 1;      // 1 ms por fila

    reg [15:0] tcnt;
    reg [1:0]  r;
    reg        frame_found;
    reg [3:0]  frame_idx;
    reg [3:0]  last_idx;
    reg [2:0]  stable;
    reg        latched;

    wire pressed = (col != 4'b1111);

    reg [1:0] cidx;
    always @* begin
        if      (!col[0]) cidx = 2'd0;
        else if (!col[1]) cidx = 2'd1;
        else if (!col[2]) cidx = 2'd2;
        else              cidx = 2'd3;
    end

    wire       found_now = frame_found | pressed;
    wire [3:0] idx_now   = pressed ? {r, cidx} : frame_idx;
    wire [1:0] nr        = r + 2'd1;

    function [7:0] map;
        input [3:0] i;
        begin
            case (i)
                4'd0:  map = "1";  4'd1:  map = "2";  4'd2:  map = "3";  4'd3:  map = "A";
                4'd4:  map = "4";  4'd5:  map = "5";  4'd6:  map = "6";  4'd7:  map = "B";
                4'd8:  map = "7";  4'd9:  map = "8";  4'd10: map = "9";  4'd11: map = "C";
                4'd12: map = "*";  4'd13: map = "0";  4'd14: map = "#";  default: map = "D";
            endcase
        end
    endfunction

    always @(posedge clk) begin
        key_valid <= 1'b0;
        if (rst) begin
            row         <= 4'b1110;
            r           <= 2'd0;
            tcnt        <= 16'd0;
            frame_found <= 1'b0;
            frame_idx   <= 4'd0;
            last_idx    <= 4'd0;
            stable      <= 3'd0;
            latched     <= 1'b0;
            key         <= 8'd0;
        end else if (tcnt == TICK) begin
            tcnt <= 16'd0;

            if (r != 2'd3) begin
                if (pressed) begin
                    frame_found <= 1'b1;
                    frame_idx   <= {r, cidx};
                end
            end else begin
                // Fin del barrido de 4 filas
                frame_found <= 1'b0;
                if (found_now) begin
                    if (stable != 3'd0 && idx_now == last_idx) begin
                        if (stable < 3'd7) stable <= stable + 3'd1;
                        if (stable == 3'd2 && !latched) begin   // 3 barridos iguales
                            key       <= map(idx_now);
                            key_valid <= 1'b1;
                            latched   <= 1'b1;
                        end
                    end else begin
                        last_idx <= idx_now;
                        stable   <= 3'd1;
                    end
                end else begin
                    stable  <= 3'd0;
                    latched <= 1'b0;
                end
            end

            r   <= nr;
            row <= ~(4'b0001 << nr);
        end else begin
            tcnt <= tcnt + 16'd1;
        end
    end
endmodule
