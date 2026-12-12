// РАСК: толчковый режим — мотор(ы) едут, пока интерфейс повторяет команду
//
//  M595 G<маска> D<1|-1> S [V<мм/с>] нажатие: ехать в сторону D
//  M595 G<маска> D<1|-1>             повтор (не реже чем раз в W мс): только продлить таймер,
//                                    остановленный мотор (концевик, M589) заново не запускается
//  M595 I<n> ...                     то же для одного мотора
//  M595 G<маска> T  /  M595 I<n> T   остановить толчок
//  M595 W<мс>                        сторожевой таймер (по умолчанию 400 мс)
//  Маска: лифты 15, аутригеры 240, X 256. Ход ограничивают концевики и мягкие пределы.
#include "../../../inc/MarlinConfig.h"
#include "../../gcode.h"
#include "../../../module/planner.h"
#include "../../../module/string_periphery.h"

void GcodeSuite::M595() {
    if (parser.seen('W')) motors.jog_timeout_ms = constrain(parser.intval('W'), 100, 5000);

    uint16_t mask = 0;
    if (parser.seen('G')) mask = (uint16_t)(parser.longval('G') & ((1L << AXIS_NUM) - 1));
    else if (parser.seen('I'))
    {
        const int n = parser.intval('I');
        if (n < 0 || n >= AXIS_NUM) return;
        mask = (uint16_t)(1u << n);
    }
    if (!mask) return;

    if (parser.seen('T')) { motors.jog_stop(mask); return; }
    if (!parser.seen('D')) return;
    const bool start = parser.seen('S');
    if (start && parser.seen('V')) motors.group_vel(mask, parser.floatval('V'));
    motors.jog(mask, parser.intval('D'), start);
}
