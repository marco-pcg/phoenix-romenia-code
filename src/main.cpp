#include "utils.h"
#include "pinout.h"
#include "battery.h"
#include "motors.h"
#include "fan.h"
#include "line_sensors.h"
#include "controllers.h"
#include "bluetooth.h"
#include "led.h"
#include "eeprom_manager.h"
#include "state_machine.h"
#include "ir.h"

// As validacoes de bring-up (bateria, motores, fan, sensores, bluetooth,
// eeprom) ficam comentadas por padrao - descomentar conforme o que
// estiver testando na bancada (cada uma delas bloqueia o boot por um
// tempo).
//
// Entrada do usuario: Bluetooth (app/terminal BLE), controle IR (KO/ST/
// SP/EX, ver lib/ir/ir.h) ou Serial Monitor como atalho de bancada
// (KO/ST/SP/EX/TM/TL/TF/TN/TB/TI/RF) - ver state_machine.cpp.

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println("Phoenix Romenia - firmware iniciado");

    battery_init();
    motors_init();
    fan_init();
    line_sensors_init();
    bluetooth_init();
    led_init();
    eeprom_manager_init();
    ir_init();

    // validar_bateria();
    // validar_motores();
    // validar_fan();
    // validar_sensores_frontais();
    // validar_bluetooth();
    // validar_led();
    // validar_eeprom();
    // validar_controllers();

    robot.init(); // ja tenta carregar a calibracao salva (eeprom_manager)
    Serial.println("Pronto. Envie KO (calibrar), ST (iniciar corrida), SP (parar) ou EX (sair) por Bluetooth, Serial ou controle IR.");
}

void loop() {
    robot.run();
}
