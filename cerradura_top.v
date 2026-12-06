// ============================================================================
//  cerradura_top.v  -  Cerradura electronica (FPGA Core EP4CE6, reloj 50 MHz)
//  Perifericos: teclado 4x4, LCD 1602A (4 bits), RFID RC522 (SPI), servo SG90,
//               buzzer, sensor magnetico MC-38, modulo Bluetooth (UART)
// ============================================================================
module cerradura_top #(
    parameter CLK_HZ = 50_000_000,

    // ---------------- CONFIGURACION DE USUARIO ----------------
	 
    parameter [31:0] PIN  = "1234",        // clave de 4 digitos (ASCII)
    parameter [31:0] UID1 = 32'hB418A3E5,  // UID de tarjeta autorizada 1
    parameter [31:0] UID2 = 32'hE767CE25,  // UID de tarjeta autorizada 2 (0 = sin usar)
    parameter OPEN_MS     = 5000,          // tiempo abierto (ms) si nadie abre la puerta
    parameter DENIED_MS   = 2000,          // tiempo del mensaje de error (ms)
    parameter LOCKOUT_S   = 10,            // bloqueo tras 3 claves erroneas (s)
    parameter SERVO_LOCK_US = 1000,        // pulso servo posicion CERRADO (us)
    parameter SERVO_OPEN_US = 2000,        // pulso servo posicion ABIERTO (us)
    parameter BUZZER_ACTIVE_LOW = 1,       // 1 si el modulo suena con nivel BAJO
    parameter BUZZER_PASSIVE    = 0,       // 1 si es buzzer pasivo (genera tono 2 kHz)
    parameter USE_DOOR          = 1,       // 0 = ignorar sensor de puerta (si no esta conectado)
    parameter DOOR_CLOSED_LEVEL = 0,       // nivel del pin con la puerta CERRADA (MC-38 NO = 0)
    parameter BT_BAUD           = 9600,    // baudios del modulo Bluetooth
    parameter DEBUG             = 0        // 1 = linea 1 de la LCD muestra diagnostico; 0 = normal
)(
    input  wire       clk,        // 50 MHz

    // Teclado 4x4
    output wire [3:0] kp_row,
    input  wire [3:0] kp_col,

    // LCD 1602A (modo 4 bits, RW a GND)
    output wire       lcd_rs,
    output wire       lcd_e,
    output wire [3:0] lcd_d,      // lcd_d[0]=D4 ... lcd_d[3]=D7

    // RC522 (SPI)
    output wire       rc_sck,
    output wire       rc_mosi,
    input  wire       rc_miso,
    output wire       rc_sda,     // SDA = chip select (SS)
    output wire       rc_rst,

    // Sensor magnetico de puerta (un cable al pin, otro a GND)
    input  wire       door,

    // Bluetooth (UART)
    input  wire       bt_rx,      // <- TXD del modulo
    output wire       bt_tx,      // -> RXD del modulo

    // Actuadores
    output wire       servo,
    output wire       buzzer
);

    // ---------------- Reset de encendido (~1.3 ms) ----------------
    reg [15:0] por = 16'd0;
    wire rst = (por != 16'hFFFF);
    always @(posedge clk) if (por != 16'hFFFF) por <= por + 1'b1;

    assign rc_rst = 1'b1;   // RC522 fuera de reset

    // ---------------- Teclado ----------------
    wire [3:0] row_n;
    wire [7:0] key;
    wire       key_valid;

    keypad4x4 #(.CLK_HZ(CLK_HZ)) u_kp (
        .clk(clk), .rst(rst),
        .row(row_n), .col(kp_col),
        .key(key), .key_valid(key_valid)
    );

    // Filas en alta impedancia cuando estan inactivas (evita cortos entre filas)
    assign kp_row[0] = row_n[0] ? 1'bz : 1'b0;
    assign kp_row[1] = row_n[1] ? 1'bz : 1'b0;
    assign kp_row[2] = row_n[2] ? 1'bz : 1'b0;
    assign kp_row[3] = row_n[3] ? 1'bz : 1'b0;

    // ---------------- Bluetooth ----------------
    wire       bt_valid;
    wire [7:0] bt_data;
    wire       bt_go;
    wire [2:0] bt_msg;

    bt_uart #(.CLK_HZ(CLK_HZ), .BAUD(BT_BAUD)) u_bt (
        .clk(clk), .rst(rst),
        .bt_rx(bt_rx), .bt_tx(bt_tx),
        .rx_valid(bt_valid), .rx_data(bt_data),
        .msg_go(bt_go), .msg_id(bt_msg)
    );

    // Teclas del teclado y caracteres del Bluetooth entran por el mismo camino
    wire       kv = key_valid | bt_valid;
    wire [7:0] kd = key_valid ? key : bt_data;

    // ---------------- Sensor de puerta ----------------
    wire door_open_raw;

    door_sensor #(.CLK_HZ(CLK_HZ), .CLOSED_LEVEL(DOOR_CLOSED_LEVEL)) u_door (
        .clk(clk), .rst(rst), .door_in(door), .door_open(door_open_raw)
    );

    wire door_open = (USE_DOOR != 0) ? door_open_raw : 1'b0;

    // ---------------- RFID ----------------
    wire        card_valid;
    wire [31:0] uid;
    wire [7:0]  rc_ver;
    wire [3:0]  rc_seen;

    rc522_reader #(.CLK_HZ(CLK_HZ)) u_rfid (
        .clk(clk), .rst(rst),
        .rc_sck(rc_sck), .rc_mosi(rc_mosi), .rc_miso(rc_miso), .rc_cs_n(rc_sda),
        .card_valid(card_valid), .uid(uid),
        .ver(rc_ver), .seen(rc_seen)
    );

    // ---------------- Diagnostico Bluetooth: ultimo byte y contador ----------------
    reg [7:0] bt_cnt  = 8'd0;
    reg [7:0] bt_last = 8'd0;
    always @(posedge clk) if (bt_valid) begin
        bt_cnt  <= bt_cnt + 8'd1;
        bt_last <= bt_data;
    end

    // ---------------- Control principal ----------------
    wire [127:0] line1, line2;
    wire         servo_open;
    wire         alarm;
    wire         beep_trig;
    wire [1:0]   beep_mode;

    lock_ctrl #(
        .CLK_HZ(CLK_HZ), .PIN(PIN), .UID1(UID1), .UID2(UID2),
        .OPEN_MS(OPEN_MS), .DENIED_MS(DENIED_MS), .LOCKOUT_S(LOCKOUT_S), .DEBUG(DEBUG)
    ) u_ctrl (
        .clk(clk), .rst(rst),
        .key_valid(kv), .key(kd), .key_is_kp(key_valid),
        .card_valid(card_valid), .uid(uid),
        .door_open(door_open),
        .dbg_ver(rc_ver), .dbg_last(bt_last), .dbg_cnt(bt_cnt), .dbg_seen(rc_seen),
        .line1(line1), .line2(line2),
        .servo_open(servo_open), .alarm(alarm),
        .beep_trig(beep_trig), .beep_mode(beep_mode),
        .bt_go(bt_go), .bt_msg(bt_msg)
    );

    // ---------------- LCD ----------------
    lcd1602 #(.CLK_HZ(CLK_HZ)) u_lcd (
        .clk(clk), .rst(rst),
        .line1(line1), .line2(line2),
        .lcd_rs(lcd_rs), .lcd_e(lcd_e), .lcd_d(lcd_d)
    );

    // ---------------- Servo ----------------
    servo_ctrl #(.CLK_HZ(CLK_HZ), .LOCK_US(SERVO_LOCK_US), .OPEN_US(SERVO_OPEN_US)) u_servo (
        .clk(clk), .rst(rst), .open(servo_open), .pwm(servo)
    );

    // ---------------- Buzzer ----------------
    buzzer_ctrl #(.CLK_HZ(CLK_HZ), .ACTIVE_LOW(BUZZER_ACTIVE_LOW), .PASSIVE(BUZZER_PASSIVE)) u_buzzer (
        .clk(clk), .rst(rst), .trig(beep_trig), .mode(beep_mode), .alarm(alarm), .buzz(buzzer)
    );

endmodule
