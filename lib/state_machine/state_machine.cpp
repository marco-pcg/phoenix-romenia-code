#include "state_machine.h"
#include "line_sensors.h"
#include "controllers.h"
#include "motors.h"
#include "fan.h"
#include "bluetooth.h"
#include "battery.h"
#include "led.h"
#include "eeprom_manager.h"
#include "config.h"
#include "ir.h"
#include <errno.h>
#include <math.h>
#include <stdlib.h>

// =====================================================================
// Entrada do usuario: Bluetooth, controle IR e Serial Monitor (o Serial
// fica como atalho de bancada, util quando nao da pra conectar um celular
// por perto) - mesmos codigos documentados na secao 8 do PLANEJAMENTO.md:
// KO, ST, SP, EX, os de diagnostico TM/TL/TF/TN/TB/TI, e RF (reset de
// fabrica da calibracao salva, PLANEJAMENTO.md secao 9).
//
// O IR (lib/ir) so cobre KO/ST/SP/EX: cada tecla vira o mesmo texto que o
// app manda, entao e so mais uma fonte em read_raw_command(), sem mudar a
// logica de estados abaixo.
// =====================================================================
enum User_Command {
    COMMAND_NONE,
    COMMAND_START_CALIBRATION, // KO
    COMMAND_START_RACE,        // ST
    COMMAND_STOP,               // SP
    COMMAND_EXIT,                 // EX
    COMMAND_TEST_MOTORS,           // TM
    COMMAND_TEST_LED,               // TL
    COMMAND_TEST_FRONTAL_SENSORS,    // TF
    COMMAND_TEST_FAN,                 // TN
    COMMAND_TEST_BATTERY,               // TB
    COMMAND_TEST_IR,                     // TI
    COMMAND_RESET_CALIBRATION            // RF
};

static User_Command parse_command(const String &command) {
    if (command == "KO") return COMMAND_START_CALIBRATION;
    if (command == "ST") return COMMAND_START_RACE;
    if (command == "SP") return COMMAND_STOP;
    if (command == "EX") return COMMAND_EXIT;
    if (command == "TM") return COMMAND_TEST_MOTORS;
    if (command == "TL") return COMMAND_TEST_LED;
    if (command == "TF") return COMMAND_TEST_FRONTAL_SENSORS;
    if (command == "TN") return COMMAND_TEST_FAN;
    if (command == "TB") return COMMAND_TEST_BATTERY;
    if (command == "TI") return COMMAND_TEST_IR;
    if (command == "RF") return COMMAND_RESET_CALIBRATION;
    return COMMAND_NONE;
}

// Comandos de PARAMETRO (KP/KI/KD/MV/FV/PR/PS, PLANEJAMENTO.md secao 8) -
// diferente dos comandos fixos acima, esses carregam um valor junto
// (ex.: "KP1.75") ou so consultam/resetam (PS/PR), por isso sao tratados
// aqui, ANTES de parse_command() virar um User_Command - nao mudam de
// estado, so gravam o valor em RAM pra o PROXIMO ST usar
// (controllers.h/fan.h).
//
// SO chamados em CALIBRACAO/SAIR (igual handle_diagnostic_command(), ver
// read_user_input_with_params() abaixo) - NAO em RACE_STATE. Motivo:
// manda confirmacao por Bluetooth, e send_bluetooth_message() tem um
// delay(10) bloqueante - aceitavel fora da corrida, mas um comando KP/MV
// chegando no meio de uma tentativa travaria o loop principal por 10ms
// bem em cima do PID (que roda a cada 1ms, ver controllers.h). Como o
// valor so aplica no PROXIMO ST de qualquer jeito, nao tem motivo real
// pra aceitar durante a corrida.
static bool parse_param_value(const String &command, float &value) {
    if (command.length() <= 2) return false;

    const char *text = command.c_str() + 2;
    const char *cursor = text;
    if (*cursor == '+' || *cursor == '-') cursor++;

    bool has_digit = false;
    while (*cursor >= '0' && *cursor <= '9') {
        has_digit = true;
        cursor++;
    }

    if (*cursor == '.') {
        cursor++;
        while (*cursor >= '0' && *cursor <= '9') {
            has_digit = true;
            cursor++;
        }
    }
    if (!has_digit) return false;

    if (*cursor == 'e' || *cursor == 'E') {
        cursor++;
        if (*cursor == '+' || *cursor == '-') cursor++;

        const char *exponent_start = cursor;
        while (*cursor >= '0' && *cursor <= '9') cursor++;
        if (cursor == exponent_start) return false;
    }
    if (*cursor != '\0') return false;

    errno = 0;
    char *end = NULL;
    value = strtof(text, &end);
    return end == cursor && errno != ERANGE && isfinite(value);
}

static bool reject_param_command(const char *parameter, const char *expected) {
    String message = "[state_machine] Comando " + String(parameter) + " invalido. " + expected;
    Serial.println(message);
    send_bluetooth_message(message);
    return true;
}

static bool handle_param_command(const String &command) {
    if (command == "PR") {
        reset_pid_overrides();
        reset_race_fan_voltage();
        Serial.println("[state_machine] Parametros de teste resetados pro padrao do codigo.");
        send_bluetooth_message("PR ok - parametros resetados");
        return true;
    }
    if (command == "PS") {
        // Consulta os valores REAIS em uso agora (default do codigo, ou
        // sobrescrito por KP/KD/MV/FV) - util pra quem conectar depois de
        // outra pessoa ja ter mudado algo, ou depois de um reboot do
        // ESP32 (que perde os overrides, ja que nao sao salvos em EEPROM).
        String status = "KP=" + String(get_pid_kp(), 3)
                       + " KD=" + String(get_pid_kd(), 3)
                       + " MV=" + String(get_motor_base_voltage(), 2) + "V"
                       + " FV=" + String(get_race_fan_voltage(), 2) + "V";
        Serial.println("[state_machine] " + status);
        send_bluetooth_message(status);
        return true;
    }
    if (command.startsWith("PR")) {
        return reject_param_command("PR", "use PR sem valor.");
    }
    if (command.startsWith("PS")) {
        return reject_param_command("PS", "use PS sem valor.");
    }
    if (command.startsWith("KP")) {
        float value;
        if (!parse_param_value(command, value) || value < 0) {
            return reject_param_command("KP", "use um numero decimal finito >= 0.");
        }
        set_pid_kp(value);
        send_bluetooth_message("KP=" + String(value, 3) + " (aplica no proximo ST)");
        return true;
    }
    if (command.startsWith("KI")) {
        float value;
        if (!parse_param_value(command, value) || value < 0) {
            return reject_param_command("KI", "use um numero decimal finito >= 0.");
        }
        set_pid_ki(value);
        send_bluetooth_message("KI=" + String(value, 3) + " (aplica no proximo ST)");
        return true;
    }
    if (command.startsWith("KD")) {
        float value;
        if (!parse_param_value(command, value) || value < 0) {
            return reject_param_command("KD", "use um numero decimal finito >= 0.");
        }
        set_pid_kd(value);
        send_bluetooth_message("KD=" + String(value, 3) + " (aplica no proximo ST)");
        return true;
    }
    if (command.startsWith("MV")) {
        float value;
        if (!parse_param_value(command, value) || value < 0 || value > MAX_MOTOR_VOLTAGE) {
            return reject_param_command("MV", "use um numero decimal finito entre 0 e 12 V.");
        }
        set_motor_base_voltage(value);
        send_bluetooth_message("MV=" + String(value, 2) + "V (aplica no proximo ST)");
        return true;
    }
    if (command.startsWith("FV")) {
        float value;
        if (!parse_param_value(command, value) || value < 0 || value > MAX_FAN_VOLTAGE) {
            return reject_param_command("FV", "use um numero decimal finito entre 0 e 12 V.");
        }
        set_race_fan_voltage(value);
        send_bluetooth_message("FV=" + String(value, 2) + "V (aplica no proximo ST)");
        return true;
    }
    return false;
}

static String read_serial_command() {
    static char line[64];
    static size_t length = 0;
    static bool discarding_line = false;

    while (Serial.available() > 0) {
        char character = (char)Serial.read();

        if (character == '\n') {
            if (discarding_line) {
                length = 0;
                discarding_line = false;
                return "";
            }

            line[length] = '\0';
            String command(line);
            command.trim();
            length = 0;
            return command;
        }

        if (discarding_line) continue;

        if (length >= sizeof(line) - 1) {
            length = 0;
            discarding_line = true;
            continue;
        }

        line[length++] = character;
    }

    return "";
}

static String read_raw_command() {
    String bluetooth_command = read_bluetooth_message();
    if (bluetooth_command != "") return bluetooth_command;

    String ir_command = read_ir_command();
    if (ir_command != "") return ir_command;

    return read_serial_command();
}

// Usado em RACE_STATE - nao tenta interpretar comando de parametro (ver
// handle_param_command() acima pro motivo). Uma string tipo "KP1.5" so
// cai no default de parse_command() (COMMAND_NONE) e e ignorada, mesmo
// comportamento de antes desses comandos existirem.
static User_Command read_user_input() {
    String raw = read_raw_command();
    if (raw == "") return COMMAND_NONE;
    return parse_command(raw);
}

// Usado em CALIBRACAO/SAIR - tenta comando de parametro primeiro.
static User_Command read_user_input_with_params() {
    String raw = read_raw_command();
    if (raw == "") return COMMAND_NONE;
    if (handle_param_command(raw)) return COMMAND_NONE;
    return parse_command(raw);
}

// Comandos de diagnostico (TM/TL/TF/TN/TB, PLANEJAMENTO.md secao 8) -
// disponiveis em CALIBRACAO e SAIR, mas NAO em RACE_STATE: rodar um
// validar_*() no meio da corrida ia brigar com o PID escrevendo nos
// motores ao mesmo tempo. Cada validar_*() e bloqueante (alguns
// segundos) - normal pra um comando de bancada, nao de corrida. Retorna
// true se tratou o comando (pra quem chamou saber que nao precisa
// processar mais nada nesse ciclo).
static bool handle_diagnostic_command(User_Command command) {
    switch (command) {
        case COMMAND_TEST_MOTORS:          validar_motores();           return true;
        case COMMAND_TEST_LED:             validar_led();               return true;
        case COMMAND_TEST_FRONTAL_SENSORS: validar_sensores_frontais(); return true;
        case COMMAND_TEST_FAN:             validar_fan();               return true;
        case COMMAND_TEST_BATTERY:         validar_bateria();           return true;
        case COMMAND_TEST_IR:              validar_ir();                return true;
        default:                           return false;
    }
}

Robot robot;

void Robot::init() {
    load_line_sensors_calibration(); // se nao tiver nada salvo, so mantem o default
    current_state = CALIBRATION_STATE;
}

void Robot::set_state(Robot_State new_state) {
    current_state = new_state;
}

void Robot::run() {
    // battery_monitoring() precisa rodar sempre, nao so dentro de
    // validar_bateria() - sem isso, get_battery_voltage() fica travada no
    // valor inicial otimista pra sempre, e a compensacao de tensao em
    // set_motor_voltage()/set_fan_voltage() nunca reflete a bateria real
    // (bug encontrado em revisao de codigo, 22/07/2026).
    battery_monitoring();
    bluetooth_check_connection();

    switch (current_state) {
        case CALIBRATION_STATE: calibration_state(); break;
        case RACE_STATE:        race_state();        break;
        case STOPPED_STATE:     stopped_state();      break;
    }
}

// Espera comando de calibrar (roda a calibracao de 5s, bloqueante - ver
// PLANEJAMENTO.md secao 5 sobre essa limitacao ja conhecida: nao da pra
// abortar no meio) ou de ja iniciar a corrida com o que estiver
// carregado (default de fabrica ou calibracao anterior).
void Robot::calibration_state() {
    User_Command command = read_user_input_with_params();
    if (handle_diagnostic_command(command)) return;

    switch (command) {
        case COMMAND_START_CALIBRATION: {
            // LED + Bluetooth: antes so tinha Serial.println() aqui - sem
            // indicador nenhum no robo fisico (nenhum LED aceso) e sem
            // nada chegando no app durante os 5s de calibracao, so no
            // Serial Monitor com cabo (achado de teste de bancada,
            // 21/09/2026). AMARELO = calibrando, VERDE por 1s = salvo.
            const char *start_msg = "[state_machine] Calibrando sensores frontais...";
            Serial.println(start_msg);
            send_bluetooth_message(start_msg);
            set_all_leds_color(YELLOW);

            calibrate_line_sensors();
            save_line_sensors_calibration(); // salva automaticamente - sem os 3 modos do projeto antigo

            set_all_leds_color(GREEN);
            delay(1000);
            clear_leds();

            const char *done_msg = "[state_machine] Calibracao concluida e salva. Envie ST pra iniciar a corrida.";
            Serial.println(done_msg);
            send_bluetooth_message(done_msg);
            break;
        }

        case COMMAND_START_RACE:
            start_race();
            break;

        case COMMAND_EXIT:
            set_state(STOPPED_STATE);
            break;

        case COMMAND_RESET_CALIBRATION:
            erase_line_sensors_calibration();
            break;

        default:
            break;
    }
}

// So anda: segue a linha com o PID, sem contar marcador/cruzamento/volta
// (decisao do usuario, PLANEJAMENTO.md secao 10) - sai daqui com o
// comando de STOP, ou sozinho se o failsafe de "saiu da linha" disparar
// (config.h - FAILSAFE_LINHA_PERDIDA).
#define FAN_UPDATE_INTERVAL_MS 20

void Robot::race_state() {
    if (PASSO_TURBINA_LIGADO) {
        float target = get_race_fan_voltage();
        float elapsed_s = (millis() - race_start_ms) / 1000.0f;
        float fan_now = min(target, (float)TAMANHO_PASSO_TURBINA * elapsed_s);

        // Reescrever o PWM a cada volta do loop (milhares de vezes por
        // segundo) so tirava tempo do PID. A cada 20ms ainda acompanha a
        // rampa (2 V/s = 0,04V por atualizacao) e a queda da bateria.
        if (millis() - last_fan_update_ms >= FAN_UPDATE_INTERVAL_MS) {
            set_fan_voltage(fan_now);
            last_fan_update_ms = millis();
        }

        if (!motors_released) {
            if (fan_now >= target - MARGEM_TURBINA_PARTIDA) {
                // Acontece 1 vez por tentativa, antes do PID comecar - o
                // delay(10) do send_bluetooth_message() nao atrapalha aqui.
                const char *msg = "[state_machine] Turbina quase no alvo - liberando motores.";
                Serial.println(msg);
                send_bluetooth_message(msg);
                controllers_init(); // zera o PID e a rampa dos motores a partir de agora
                line_lost_since = 0;
                motors_released = true;
                set_all_leds_color(BLUE);
            } else {
                // Ainda subindo a turbina: robo parado, sem PID nem failsafe
                // de linha perdida - mas STOP continua valendo.
                if (read_user_input() == COMMAND_STOP) {
                    Serial.println("[state_machine] STOP recebido.");
                    set_state(STOPPED_STATE);
                }
                return;
            }
        }
    }

    line_pid.run();

    if (FAILSAFE_LINHA_PERDIDA) {
        if (line_sensors_is_on_line()) {
            line_lost_since = 0;
        } else {
            if (line_lost_since == 0) line_lost_since = millis();

            if (millis() - line_lost_since >= FAILSAFE_LINHA_PERDIDA_TIMEOUT_MS) {
                Serial.println("[state_machine] Failsafe: linha perdida ha muito tempo, parando.");
                set_state(STOPPED_STATE);
                return;
            }
        }
    }

    if (read_user_input() == COMMAND_STOP) {
        Serial.println("[state_machine] STOP recebido.");
        set_state(STOPPED_STATE);
    }
}

// Inicia a corrida com a calibracao ATUAL (a que ja estiver carregada em
// RAM), sem exigir uma recalibracao de 5s antes - chamado tanto de
// CALIBRACAO quanto de PARADO (ver stopped_state() logo abaixo: sem isso,
// ST sozinho nao fazia nada depois de um SP, so KO - bug de UX achado em
// teste de bancada, 21/09/2026).
void Robot::start_race() {
    Serial.println("[state_machine] Iniciando corrida.");
    race_start_ms = millis();
    last_fan_update_ms = race_start_ms;
    line_lost_since = 0; // zera o cronometro do failsafe pra essa tentativa

    // LEDs da corrida: ROXO = parado esperando a turbina subir, AZUL =
    // correndo. Trocados so nas transicoes, nunca a cada volta do loop -
    // FastLED.show() trava as interrupcoes enquanto escreve nos LEDs.
    if (PASSO_TURBINA_LIGADO) {
        // Turbina sobe em race_state(); motores so liberam perto do alvo.
        brake_motors(true);
        set_fan_voltage(0);
        motors_released = false;
        set_all_leds_color(PURPLE);
    } else {
        // Liga a turbina no valor configurado (FV) - 0 (padrao) mantem o
        // comportamento de sempre: turbina desligada durante a corrida.
        controllers_init();
        set_fan_voltage(get_race_fan_voltage());
        motors_released = true;
        set_all_leds_color(BLUE);
    }
    set_state(RACE_STATE);
}

// Estado "parado": freia e desliga tudo. Aceita KO pra voltar direto pra
// CALIBRACAO (nova tentativa, sem precisar resetar a placa - decisao do
// usuario, PLANEJAMENTO.md secao 12) ou ST pra retomar a corrida direto
// com a calibracao que ja estava carregada, sem passar por CALIBRACAO -
// ou fica parado esperando um desses dois comandos indefinidamente.
void Robot::stopped_state() {
    static bool announced = false;
    if (!announced) {
        brake_motors(true);
        set_fan_voltage(0);
        clear_leds();
        Serial.println("[state_machine] Parado. Envie KO pra recalibrar ou ST pra retomar a corrida.");

        // Fora da corrida, entao o delay(10) do envio por Bluetooth nao
        // atrapalha o PID.
        String timing = pid_timing_report();
        if (timing != "") {
            Serial.println("[state_machine] " + timing);
            send_bluetooth_message(timing);
        }
        announced = true;
    }

    User_Command command = read_user_input_with_params();
    if (handle_diagnostic_command(command)) return;

    if (command == COMMAND_START_CALIBRATION) {
        Serial.println("[state_machine] Nova tentativa - voltando pra calibracao.");
        announced = false;
        set_state(CALIBRATION_STATE);
    } else if (command == COMMAND_START_RACE) {
        announced = false;
        start_race();
    }
}
