// РАСК: групповое управление моторами (все моторы маски трогаются одновременно)
//
//  G<маска> — биты моторов: лифты 15 (0x0F), аутригеры 240 (0xF0), X 256 (0x100), все 511
//  M594 G<m> V<мм/с>      скорость всем моторам маски
//  M594 G<m> A<ускор.>    ускорение всем моторам маски
//  M594 G<m> S<мм>        относительное перемещение всех на одно расстояние (L — в шагах)
//  M594 G<m> P<мм>        перемещение всех в одну координату (L — в шагах)
//  M594 G<m> H            базирование всех (каждый до своего концевика)
//  M594 G<m> T            остановить всех
#include "../../../inc/MarlinConfig.h"
#include "../../gcode.h"
#include "../../../module/planner.h"
#include "../../../module/string_periphery.h"

void GcodeSuite::M594() {
    if (!parser.seen('G')) return;
    const uint16_t mask = (uint16_t)(parser.longval('G') & ((1L << AXIS_NUM) - 1));
    if (!mask) return;

    if (parser.seen('T')) { motors.group_stop(mask); return; }
    if (parser.seen('V')) motors.group_vel(mask, parser.floatval('V'));
    if (parser.seen('A')) motors.group_acs(mask, parser.floatval('A'));

    const bool in_steps = parser.seen('L');
    if (parser.seen('S'))      motors.group_move(mask, in_steps ? (float)parser.longval('S') : parser.floatval('S'), false, in_steps);
    else if (parser.seen('P')) motors.group_move(mask, in_steps ? (float)parser.longval('P') : parser.floatval('P'), true,  in_steps);
    else if (parser.seen('H')) motors.group_home(mask);
}
