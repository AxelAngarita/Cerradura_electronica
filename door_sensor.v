// ============================================================================
//  door_sensor.v  -  Sensor magnetico de puerta (MC-38) con antirrebote
//  Cableado: un cable al pin de la FPGA (con pull-up interno), el otro a GND.
//  CLOSED_LEVEL = nivel del pin cuando la puerta esta CERRADA (iman junto al sensor).
//    MC-38 normalmente abierto (NO): con iman se cierra -> pin en 0  => CLOSED_LEVEL = 0
//  door_open = 1 cuando la puerta esta abierta.
// ============================================================================
module door_sensor #(
    parameter CLK_HZ       = 50_000_000,
    parameter CLOSED_LEVEL = 0,
    parameter DEBOUNCE_MS  = 20
)(
    input  wire clk,
    input  wire rst,
    input  wire door_in,
    output reg  door_open
);
    localparam MAXC = (CLK_HZ/1000) * DEBOUNCE_MS;
    localparam CL   = (CLOSED_LEVEL != 0) ? 1'b1 : 1'b0;

    reg        s1, s2, stable;
    reg [23:0] cnt;

    always @(posedge clk) begin
        s1 <= door_in;
        s2 <= s1;
        if (rst) begin
            cnt       <= 24'd0;
            stable    <= CL;
            door_open <= 1'b0;
        end else begin
            if (s2 != stable) begin
                if (cnt == MAXC) begin
                    stable <= s2;
                    cnt    <= 24'd0;
                end else begin
                    cnt <= cnt + 24'd1;
                end
            end else begin
                cnt <= 24'd0;
            end
            door_open <= (stable != CL);
        end
    end
endmodule
