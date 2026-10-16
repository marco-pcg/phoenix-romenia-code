#ifndef __IR_H__
#define __IR_H__

#include "utils.h"

// =====================================================================
// Receptor de infravermelho no GPIO4 (IR_RECEIVER_PIN, pinout.h), lido
// com a lib IRremoteESP8266. O IR e so mais uma fonte de comando, igual
// ao Bluetooth e ao Serial: cada tecla vira o MESMO texto que o app manda
// ("ST", "SP", ...), entao a maquina de estados nao muda nada.
//
// Os codigos abaixo sao os do controle Sony usado com o robo antigo
// (bia-senna-code-2026/lib/ir/ir.h), com as mesmas teclas que ele ja
// usava. Se o controle for outro, rodar o comando TI, apertar cada tecla
// e copiar o codigo mostrado pra ca.
// =====================================================================
#define IR_KEY_START_CALIBRATION 0xA50   // INPUT (Sony)  -> KO
#define IR_KEY_START_RACE        0xA90   // POWER (Sony)  -> ST
#define IR_KEY_STOP              0xCE9   // STOP (Sony)   -> SP
#define IR_KEY_EXIT              0xC70   // EXIT (Sony)   -> EX

// Segurar a tecla faz o controle repetir o codigo varias vezes por
// segundo - so aceita de novo a mesma tecla depois de ela ficar solta
// esse tempo, pra um aperto virar um comando so.
#define IR_REPEAT_IGNORE_MS 250

void ir_init();

// Comando da tecla apertada ("KO", "ST", "SP", "EX"), ou "" se nao chegou
// nada (ou chegou uma tecla que nao esta mapeada).
String read_ir_command();

// TI: mostra por 15s o protocolo e o codigo de cada tecla recebida
// (Serial + Bluetooth), pra descobrir os codigos de um controle novo.
void validar_ir();

#endif /* __IR_H__ */
