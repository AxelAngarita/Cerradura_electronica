// ============================================================================
//  servo_ctrl.v  -  PWM de servomotor (periodo 20 ms)
//  open=0 -> pulso LOCK_US (cerrado),  open=1 -> pulso OPEN_US (abierto)
// ============================================================================
module servo_ctrl #(
    parameter CLK_HZ  = 50_000_000,
    parameter LOCK_US = 1000,
    parameter OPEN_US = 2000
)(
    input  wire clk,
    input  wire rst,
    input  wire open,
    output reg  pwm
);
    localparam PERIOD     = CLK_HZ/1;                  // 1s
    localparam PULSE_LOCK = (CLK_HZ/1_000_000)*LOCK_US;
    localparam PULSE_OPEN = (CLK_HZ/1_000_000)*OPEN_US;

    reg [19:0] cnt;

    always @(posedge clk) begin
        if (rst || cnt == PERIOD-1) cnt <= 20'd0;
        else                        cnt <= cnt + 20'd1;

        pwm <= (cnt < (open ? PULSE_OPEN : PULSE_LOCK));
    end
endmodule