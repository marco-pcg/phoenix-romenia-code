#include "ir.h"
#include "pinout.h"
#include "bluetooth.h"
#include <IRrecv.h>
#include <IRutils.h>

// save_buffer = true: copia o resultado pra um buffer proprio, entao o
// receptor ja volta a escutar (resume) enquanto o codigo e tratado.
static IRrecv ir_receiver(IR_RECEIVER_PIN, 1024, 15, true);
static decode_results ir_result;

static uint64_t last_code = 0;
static unsigned long last_code_ms = 0;

struct Ir_Key_Mapping {
    uint64_t code;
    const char *command;
};

static const Ir_Key_Mapping ir_keymap[] = {
    {IR_KEY_START_CALIBRATION, "KO"},
    {IR_KEY_START_RACE,        "ST"},
    {IR_KEY_STOP,              "SP"},
    {IR_KEY_EXIT,              "EX"},
};

static const char *command_for_code(uint64_t code) {
    for (const Ir_Key_Mapping &key : ir_keymap) {
        if (key.code == code) return key.command;
    }
    return nullptr;
}

void ir_init() {
    ir_receiver.enableIRIn();
}

// Devolve true e preenche ir_result se chegou um codigo NOVO (descarta os
// codigos de repeticao de tecla segurada).
static bool receive_new_code() {
    if (!ir_receiver.decode(&ir_result)) return false;
    ir_receiver.resume();

    unsigned long now = millis();
    bool is_repeat = ir_result.repeat
                  || (ir_result.value == last_code && now - last_code_ms < IR_REPEAT_IGNORE_MS);

    // Atualiza o horario mesmo nas repeticoes: enquanto a tecla estiver
    // segurada, ela continua sendo ignorada.
    if (!ir_result.repeat) last_code = ir_result.value;
    last_code_ms = now;

    return !is_repeat;
}

String read_ir_command() {
    if (!receive_new_code()) return "";

    const char *command = command_for_code(ir_result.value);
    return command ? String(command) : String("");
}

void validar_ir() {
    const char *start_msg = "[validar_ir] Aperte as teclas do controle (15s). Qualquer comando BT/Serial encerra.";
    Serial.println(start_msg);
    send_bluetooth_message(start_msg);

    unsigned long start_time = millis();
    while (millis() - start_time < 15000) {
        if (receive_new_code()) {
            const char *command = command_for_code(ir_result.value);
            String line = "IR " + typeToString(ir_result.decode_type)
                        + " 0x" + uint64ToString(ir_result.value, HEX)
                        + " (" + String(ir_result.bits) + " bits) -> "
                        + (command ? command : "sem comando");
            Serial.println("[validar_ir] " + line);
            send_bluetooth_message(line);
        }

        if (read_bluetooth_message() != "") break;
        if (Serial.available()) {
            Serial.readStringUntil('\n');
            break;
        }
        delay(10);
    }

    Serial.println("[validar_ir] fim");
    send_bluetooth_message("[validar_ir] fim");
}
