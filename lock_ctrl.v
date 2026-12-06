// ============================================================================
//  lock_ctrl.v  -  Logica principal de la cerradura
//  - Clave de 4 digitos (se valida sola al teclear el 4to digito). '*' borra.
//    Los mismos caracteres pueden llegar por Bluetooth (se mezclan en el top).
//  - CAMBIAR CLAVE (solo desde el teclado fisico): en estado CERRADO pulsa 'A',
//    escribe la clave actual, la clave nueva y repitela. '#' cancela.
//    La clave nueva vive en registros de la FPGA: al apagar/reconfigurar vuelve
//    a la clave del parametro PIN.
//  - Tarjeta RFID autorizada (UID1 / UID2).
//  - 3 claves erroneas -> bloqueo de LOCKOUT_S segundos.
//  - Sensor de puerta: si la puerta se abre estando CERRADA -> ALARMA hasta que
//    se ingrese clave o tarjeta validas. Estando ABIERTA, se vuelve a cerrar
//    sola cuando la puerta se abre y se cierra de nuevo (o por tiempo si nadie
//    la abrio). '#' cierra de inmediato (solo si la puerta esta cerrada).
//  - Si pasas una tarjeta NO autorizada, la LCD muestra su UID en hexadecimal.
//  - Cada cambio de estado genera un mensaje de texto para el Bluetooth.
// ============================================================================
module lock_ctrl #(
    parameter CLK_HZ      = 50_000_000,
    parameter [31:0] PIN  = "1234",
    parameter [31:0] UID1 = 32'hDEADBEEF,
    parameter [31:0] UID2 = 32'h00000000,
    parameter OPEN_MS     = 5000,
    parameter DENIED_MS   = 2000,
    parameter LOCKOUT_S   = 10,
    parameter DEBUG       = 0
)(
    input  wire         clk,
    input  wire         rst,
    input  wire         key_valid,
    input  wire [7:0]   key,
    input  wire         key_is_kp,    // 1 = la tecla viene del teclado fisico (0 = Bluetooth)
    input  wire         card_valid,
    input  wire [31:0]  uid,
    input  wire         door_open,
    input  wire [7:0]   dbg_ver,
    input  wire [7:0]   dbg_last,
    input  wire [7:0]   dbg_cnt,
    input  wire [3:0]   dbg_seen,
    output reg  [127:0] line1,
    output reg  [127:0] line2,
    output wire         servo_open,
    output wire         alarm,
    output reg          beep_trig,
    output reg  [1:0]   beep_mode,
    output reg          bt_go,
    output reg  [2:0]   bt_msg
);
    localparam [3:0] ST_LOCKED   = 4'd0,
                     ST_OPEN     = 4'd1,
                     ST_DENIED   = 4'd2,
                     ST_LOCKOUT  = 4'd3,
                     ST_ALARM    = 4'd4,
                     ST_CHG_OLD  = 4'd5,
                     ST_CHG_NEW  = 4'd6,
                     ST_CHG_CONF = 4'd7,
                     ST_CHG_END  = 4'd8;

    reg [3:0]  st;
    reg [2:0]  n;            // digitos tecleados
    reg [31:0] entry;
    reg [31:0] pin_reg;      // clave vigente (arranca con el parametro PIN)
    reg [31:0] new_pin;      // clave nueva mientras se confirma
    reg        chg_ok;       // resultado del cambio de clave
    reg [1:0]  fails;
    reg        deny_card;
    reg [31:0] last_uid;
    reg [15:0] tmr;          // ms desde que se entro al estado
    reg [6:0]  secs;
    reg        was_open;     // la puerta se abrio durante ST_OPEN

    wire kp_ev = key_valid & key_is_kp;   // tecla fisica

    // ---- Tick de 1 ms ----
    reg [15:0] mscnt;
    wire ms_tick = (mscnt == CLK_HZ/1000 - 1);
    always @(posedge clk) begin
        if (rst || ms_tick) mscnt <= 16'd0;
        else                mscnt <= mscnt + 16'd1;
    end

    assign servo_open = (st == ST_OPEN);
    assign alarm      = (st == ST_ALARM);

    always @(posedge clk) begin
        beep_trig <= 1'b0;
        if (rst) begin
            st <= ST_LOCKED; n <= 3'd0; entry <= 32'd0; fails <= 2'd0;
            deny_card <= 1'b0; last_uid <= 32'd0; tmr <= 16'd0; secs <= 7'd0;
            beep_mode <= 2'd0; was_open <= 1'b0;
            pin_reg <= PIN; new_pin <= 32'd0; chg_ok <= 1'b0;
        end else begin
            if (ms_tick) tmr <= tmr + 16'd1;

            case (st)
                // ------------------------------------------------------
                ST_LOCKED: begin
                    if (door_open) begin
                        st <= ST_ALARM; n <= 3'd0; entry <= 32'd0;
                    end else if (key_valid) begin
                        if (key == "*") begin
                            n <= 3'd0; entry <= 32'd0;
                            beep_mode <= 2'd1; beep_trig <= 1'b1;
                        end else if (key == "A" && key_is_kp) begin
                            // entrar al modo "cambiar clave" (solo teclado fisico)
                            st <= ST_CHG_OLD; n <= 3'd0; entry <= 32'd0;
                            beep_mode <= 2'd1; beep_trig <= 1'b1;
                        end else if (key >= "0" && key <= "9") begin
                            if (n == 3'd3) begin
                                n <= 3'd0; entry <= 32'd0;
                                if ({entry[23:0], key} == pin_reg) begin
                                    st <= ST_OPEN; tmr <= 16'd0; fails <= 2'd0;
                                    beep_mode <= 2'd2; beep_trig <= 1'b1;
                                end else if (fails == 2'd2) begin
                                    st <= ST_LOCKOUT; tmr <= 16'd0; secs <= LOCKOUT_S;
                                    fails <= 2'd0; deny_card <= 1'b0;
                                    beep_mode <= 2'd3; beep_trig <= 1'b1;
                                end else begin
                                    st <= ST_DENIED; tmr <= 16'd0; fails <= fails + 2'd1;
                                    deny_card <= 1'b0;
                                    beep_mode <= 2'd3; beep_trig <= 1'b1;
                                end
                            end else begin
                                entry <= {entry[23:0], key};
                                n     <= n + 3'd1;
                                beep_mode <= 2'd1; beep_trig <= 1'b1;
                            end
                        end
                    end else if (card_valid) begin
                        n <= 3'd0; entry <= 32'd0;
                        if (uid == UID1 || uid == UID2) begin
                            st <= ST_OPEN; tmr <= 16'd0; fails <= 2'd0;
                            beep_mode <= 2'd2; beep_trig <= 1'b1;
                        end else begin
                            st <= ST_DENIED; tmr <= 16'd0;
                            deny_card <= 1'b1; last_uid <= uid;
                            beep_mode <= 2'd3; beep_trig <= 1'b1;
                        end
                    end
                end

                // ------------------------------------------------------
                ST_OPEN: begin
                    if (door_open) was_open <= 1'b1;
                    if (was_open && !door_open) begin
                        // se abrio y se volvio a cerrar -> cerrar cerradura
                        st <= ST_LOCKED; n <= 3'd0; entry <= 32'd0; was_open <= 1'b0;
                    end else if (!door_open && !was_open &&
                                 (tmr >= OPEN_MS || (key_valid && key == "#"))) begin
                        st <= ST_LOCKED; n <= 3'd0; entry <= 32'd0;
                    end
                end

                // ------------------------------------------------------
                ST_DENIED: begin
                    if (tmr >= DENIED_MS) st <= ST_LOCKED;
                end

                // ------------------------------------------------------
                ST_LOCKOUT: begin
                    if (ms_tick && tmr == 16'd999) begin
                        tmr  <= 16'd0;
                        secs <= secs - 7'd1;
                        if (secs == 7'd1) st <= ST_LOCKED;
                    end
                end

                // ------------------------------------------------------
                ST_ALARM: begin   // sigue sonando hasta clave o tarjeta validas
                    if (key_valid) begin
                        if (key == "*") begin
                            n <= 3'd0; entry <= 32'd0;
                        end else if (key >= "0" && key <= "9") begin
                            if (n == 3'd3) begin
                                n <= 3'd0; entry <= 32'd0;
                                if ({entry[23:0], key} == pin_reg) begin
                                    st <= ST_OPEN; tmr <= 16'd0; fails <= 2'd0;
                                    beep_mode <= 2'd2; beep_trig <= 1'b1;
                                end else begin
                                    beep_mode <= 2'd3; beep_trig <= 1'b1;
                                end
                            end else begin
                                entry <= {entry[23:0], key};
                                n     <= n + 3'd1;
                                beep_mode <= 2'd1; beep_trig <= 1'b1;
                            end
                        end
                    end else if (card_valid && (uid == UID1 || uid == UID2)) begin
                        st <= ST_OPEN; tmr <= 16'd0; fails <= 2'd0;
                        n <= 3'd0; entry <= 32'd0;
                        beep_mode <= 2'd2; beep_trig <= 1'b1;
                    end
                end

                // ------------------------------------------------------
                //  CAMBIO DE CLAVE: actual -> nueva -> repetir nueva
                //  ('*' borra lo tecleado, '#' cancela). Solo teclado fisico.
                // ------------------------------------------------------
                ST_CHG_OLD, ST_CHG_NEW, ST_CHG_CONF: begin
                    if (door_open) begin
                        st <= ST_ALARM; n <= 3'd0; entry <= 32'd0;
                    end else if (kp_ev) begin
                        if (key == "#") begin
                            st <= ST_LOCKED; n <= 3'd0; entry <= 32'd0;
                            beep_mode <= 2'd1; beep_trig <= 1'b1;
                        end else if (key == "*") begin
                            n <= 3'd0; entry <= 32'd0;
                            beep_mode <= 2'd1; beep_trig <= 1'b1;
                        end else if (key >= "0" && key <= "9") begin
                            if (n == 3'd3) begin
                                n <= 3'd0; entry <= 32'd0;
                                case (st)
                                    ST_CHG_OLD: begin
                                        if ({entry[23:0], key} == pin_reg) begin
                                            st <= ST_CHG_NEW;
                                            beep_mode <= 2'd1; beep_trig <= 1'b1;
                                        end else if (fails == 2'd2) begin
                                            st <= ST_LOCKOUT; tmr <= 16'd0; secs <= LOCKOUT_S;
                                            fails <= 2'd0; deny_card <= 1'b0;
                                            beep_mode <= 2'd3; beep_trig <= 1'b1;
                                        end else begin
                                            st <= ST_DENIED; tmr <= 16'd0; fails <= fails + 2'd1;
                                            deny_card <= 1'b0;
                                            beep_mode <= 2'd3; beep_trig <= 1'b1;
                                        end
                                    end
                                    ST_CHG_NEW: begin
                                        new_pin <= {entry[23:0], key};
                                        st <= ST_CHG_CONF;
                                        beep_mode <= 2'd1; beep_trig <= 1'b1;
                                    end
                                    default: begin   // ST_CHG_CONF
                                        tmr <= 16'd0;
                                        st  <= ST_CHG_END;
                                        if ({entry[23:0], key} == new_pin) begin
                                            pin_reg <= new_pin;
                                            chg_ok  <= 1'b1;
                                            beep_mode <= 2'd2; beep_trig <= 1'b1;
                                        end else begin
                                            chg_ok  <= 1'b0;
                                            beep_mode <= 2'd3; beep_trig <= 1'b1;
                                        end
                                    end
                                endcase
                            end else begin
                                entry <= {entry[23:0], key};
                                n     <= n + 3'd1;
                                beep_mode <= 2'd1; beep_trig <= 1'b1;
                            end
                        end
                    end
                end

                // ------------------------------------------------------
                ST_CHG_END: begin
                    if (tmr >= DENIED_MS) st <= ST_LOCKED;
                end

                default: st <= ST_LOCKED;
            endcase
        end
    end

    // ======================= Mensajes para el Bluetooth =======================
    // 1=ABIERTO 2=CERRADO 3=DENEGADO 4=ALERTA PUERTA 5=BLOQUEADO 6=TARJETA INVALIDA
    // (los estados de cambio de clave no envian mensaje)
    reg [3:0] st_d;
    always @(posedge clk) begin
        bt_go <= 1'b0;
        if (rst) begin
            st_d <= ST_LOCKED;
            bt_msg <= 3'd0;
        end else begin
            st_d <= st;
            if (st != st_d) begin
                case (st)
                    ST_LOCKED:  begin bt_go <= 1'b1; bt_msg <= 3'd2; end
                    ST_OPEN:    begin bt_go <= 1'b1; bt_msg <= 3'd1; end
                    ST_DENIED:  begin bt_go <= 1'b1; bt_msg <= deny_card ? 3'd6 : 3'd3; end
                    ST_LOCKOUT: begin bt_go <= 1'b1; bt_msg <= 3'd5; end
                    ST_ALARM:   begin bt_go <= 1'b1; bt_msg <= 3'd4; end
                    default:    ;
                endcase
            end
        end
    end

    // ======================= Textos de la LCD =======================
    function [7:0] hx;
        input [3:0] v;
        begin
            hx = (v < 4'd10) ? (8'h30 + {4'h0, v}) : (8'h37 + {4'h0, v});
        end
    endfunction

    wire [7:0] s0 = (n > 3'd0) ? "*" : "_";
    wire [7:0] s1 = (n > 3'd1) ? "*" : "_";
    wire [7:0] s2 = (n > 3'd2) ? "*" : "_";
    wire [7:0] s3 = (n > 3'd3) ? "*" : "_";

    wire [7:0] fdigit = 8'h30 + {6'b0, fails};

    wire [6:0] tens_v  = secs / 7'd10;
    wire [6:0] units_v = secs % 7'd10;
    wire [7:0] tens    = 8'h30 + {1'b0, tens_v};
    wire [7:0] units   = 8'h30 + {1'b0, units_v};

    always @* begin
        line1 = "                ";
        line2 = "                ";
        case (st)
            ST_LOCKED: begin
                if (DEBUG != 0)
                    line1 = {"V", hx(dbg_ver[7:4]), hx(dbg_ver[3:0]),
                             " B", hx(dbg_last[7:4]), hx(dbg_last[3:0]),
                             " N", hx(dbg_cnt[7:4]), hx(dbg_cnt[3:0]),
                             " S", hx(dbg_seen), "  "};
                else
                    line1 = "    CERRADO     ";
                line2 = {"Clave: ", s0, s1, s2, s3, "     "};
            end
            ST_OPEN: begin
                line1 = "    ABIERTO     ";
                if (door_open) line2 = "Puerta abierta  ";
                else           line2 = "Bienvenido      ";
            end
            ST_DENIED: begin
                if (deny_card) begin
                    line1 = "TARJETA INVALIDA";
                    line2 = {"UID:",
                             hx(last_uid[31:28]), hx(last_uid[27:24]),
                             hx(last_uid[23:20]), hx(last_uid[19:16]),
                             hx(last_uid[15:12]), hx(last_uid[11:8]),
                             hx(last_uid[7:4]),   hx(last_uid[3:0]),
                             "    "};
                end else begin
                    line1 = "ACCESO DENEGADO ";
                    line2 = {"Intentos: ", fdigit, "/3   "};
                end
            end
            ST_LOCKOUT: begin
                line1 = "   BLOQUEADO    ";
                line2 = {"Espere ", tens, units, " s     "};
            end
            ST_CHG_OLD: begin
                line1 = "CLAVE ACTUAL    ";
                line2 = {"Clave: ", s0, s1, s2, s3, "     "};
            end
            ST_CHG_NEW: begin
                line1 = "NUEVA CLAVE     ";
                line2 = {"Clave: ", s0, s1, s2, s3, "     "};
            end
            ST_CHG_CONF: begin
                line1 = "REPITA CLAVE    ";
                line2 = {"Clave: ", s0, s1, s2, s3, "     "};
            end
            ST_CHG_END: begin
                if (chg_ok) begin
                    line1 = "CLAVE CAMBIADA  ";
                    line2 = "Guardada        ";
                end else begin
                    line1 = "NO COINCIDEN    ";
                    line2 = "Intente de nuevo";
                end
            end
            default: begin   // ST_ALARM
                line1 = "  !! ALERTA !!  ";
                line2 = {"Clave: ", s0, s1, s2, s3, "     "};
            end
        endcase
    end
endmodule
