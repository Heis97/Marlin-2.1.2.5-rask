// РАСК: тормоза лифтов и общие настройки концевиков
//
//  M592 I<b> S<0|1>   тормоз b (0..3): 1 — отпустить, 0 — зажать (для ручного режима A0)
//  M592 I<b> X<n>     тормоз b принадлежит мотору n (по умолчанию тормоз b — мотор b)
//  M592 A<0|1>        1 — авторежим: тормоз отпускается перед движением и зажимается после остановки
//                     0 — ручной режим: мотор с зажатым тормозом не двигается
//  M592 L<0|1>        уровень выхода HEx, при котором тормоз ОТПУЩЕН (1 — подано питание)
//  M592 D<мс>         пауза после отпускания тормоза до начала движения
//  M592 T<мс>         пауза после остановки до зажатия тормоза
//  M592 B<мс>         антидребезг концевиков
//  M592 G<0|1>        1 — концевик одного мотора группы (M594) останавливает всю группу
//  M592 E<маска>      у каких моторов концевики работают (бит n — мотор n; 511 — у всех, 0 — ни у кого).
//                     Мотор с выключенными концевиками ездит без упоров, базирование для него запрещено.
//  M592 Q             зажать все тормоза сейчас
#include "../../../inc/MarlinConfig.h"
#include "../../gcode.h"
#include "../../../module/planner.h"
#include "../../../module/string_periphery.h"

void GcodeSuite::M592() {
    if (parser.seen('A')) motors.brake_auto = parser.intval('A') ? 1 : 0;
    if (parser.seen('L')) { motors.brake_release_level = parser.intval('L') ? 1 : 0; motors.brake_apply_level(); }
    if (parser.seen('D')) motors.brake_on_delay_ms  = constrain(parser.intval('D'), 0, 10000);
    if (parser.seen('T')) motors.brake_off_delay_ms = constrain(parser.intval('T'), 0, 60000);
    if (parser.seen('B')) motors.end_debounce_ms    = constrain(parser.intval('B'), 0, 1000);
    if (parser.seen('G')) motors.group_stop_on_limit = parser.intval('G') ? 1 : 0;
    if (parser.seen('E')) motors.end_enable_mask = (uint16_t)(parser.longval('E') & ((1L << AXIS_NUM) - 1));

    if (parser.seen('I'))
    {
        const int b = parser.intval('I');
        if (b < 0 || b >= BRAKE_NUM) return;
        if (parser.seen('X'))
        {
            const int ax = parser.intval('X');
            if (ax >= -1 && ax < AXIS_NUM) motors.brake_axis[b] = ax;
        }
        if (parser.seen('S'))
        {
            const bool rel = parser.intval('S') != 0;
            const int ax = motors.brake_axis[b];
            // зажимать тормоз у едущей оси нельзя — сначала остановить
            if (!rel && ax >= 0 && ax < AXIS_NUM && motors._steps[ax] != 0) motors.step(0L, (byte)ax);
            motors.brake_write((byte)b, rel);
        }
    }

    if (parser.seen('Q'))
    {
        for (int i = 0; i < BRAKE_NUM; i++)
        {
            const int ax = motors.brake_axis[i];
            if (ax >= 0 && ax < AXIS_NUM && motors._steps[ax] != 0) motors.step(0L, (byte)ax);
        }
        motors.brake_engage_all();
    }
}
