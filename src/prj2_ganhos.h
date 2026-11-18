/* Ganhos do controle no espaço de estados com canal I e observador de perturbações senoidais (Prj2CDig).
 * GERADO por sim/Prj2CDig/Prj2CDig_p1_projeto.m: não editar à mão.
 *
 * Modelo P2DZ de 02/11: Kp = 0.0021229 ºC/contagem, Tp1 = 308.43 s, Tp2 = 33.25 s, Tz = 253.29 s, Td = 4.508 s
 * Ts = Td/2 = 2.2540 s, ZOH exato; projeto: Mp = 30 %, Tp = 30 s (projeto com 26 s, wn = 0.1294 rad/s), w0 = 0.0982 rad/s
 *
 * y = T - Ta (ºC), r = R - Ta (ºC), u em contagens do PWM de 16 bits. A cada amostra:
 *   u     = PRJ2_NB r + PRJ2_KI xi - PRJ2_K z[0..3]
 *   U     = u - z[4]                      (z[4] = perturbação estimada, We; só com o ObsW ligado)
 *   Us    = sat(U, 0, 65535)
 *   xi   += R - T                          (só se U == Us, com o anti-windup ligado)
 *   z     = PRJ2_PHA z + PRJ2_BO (Us + We - z[4]) + PRJ2_L (y - z[3])
 */
#pragma once

#define PRJ2_TS_S   2.254000f
#define PRJ2_NZ     6 // estados do observador: 4 do processo (z[3] = y estimado) + 2 do gerador de senoide

static const float PRJ2_K[4]  = { -8.63900466f, -337.012991f, 6675.56044f, 43.6937322f };
static const float PRJ2_KI    = 43.6937322f;
static const float PRJ2_NB    = 666.644076f;
static const float PRJ2_L[PRJ2_NZ]  = { 81.377056f, 16.562f, 0.936239086f, 0.667950879f, 773.879551f, 1117.54178f };
static const float PRJ2_BO[PRJ2_NZ] = { 0.0021229f, 0.0021229f, 0.0f, 0.0f, 0.0f, 0.0f };
static const float PRJ2_PHA[PRJ2_NZ][PRJ2_NZ] = {
    { 0.992718659f, 0.0f, 0.0f, 0.0f, 0.0021229f, 0.0f },
    { 0.0f, 0.934457181f, 0.0f, 0.0f, 0.0021229f, 0.0f },
    { 0.00145902002f, 0.0524094846f, 0.0f, 0.0f, 0.0f, 0.0f },
    { 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f },
    { 0.0f, 0.0f, 0.0f, 0.0f, 1.95123203f, -1.0f },
    { 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f },
};
