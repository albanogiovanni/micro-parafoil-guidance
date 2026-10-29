/*
 * Viento del escenario del paper: desplazamiento por tramo [m] para N = 31
 * (30 tramos), tal como lo define el notebook de la implementación de
 * referencia (antoineleeman/parafoil_SCP_guidance, celda 0, matriz W).
 * Para otro N, main.c lo remuestrea.
 */
#ifndef REF_WIND_H
#define REF_WIND_H

#define REF_WIND_SEGMENTS 30

static const float REF_WIND[REF_WIND_SEGMENTS][2] = {
    {17.962089f, -11.148627f},
    {17.563688f, -13.830189f},
    {20.618381f, -17.732203f},
    {25.183340f, -8.101915f},
    {22.520745f, -2.337718f},
    {26.772933f, -0.711337f},
    {25.572870f, 7.327631f},
    {20.513868f, 2.850305f},
    {18.427108f, -2.263703f},
    {21.367854f, -2.013299f},
    {18.124895f, -3.882819f},
    {14.948871f, -0.607673f},
    {12.874919f, -3.663189f},
    {13.097453f, -3.939419f},
    {7.219076f, -1.415788f},
    {-1.459937f, 8.081549f},
    {7.740678f, 10.921294f},
    {10.374888f, 6.363180f},
    {4.487651f, 6.274155f},
    {5.468721f, -6.860869f},
    {-1.681471f, -4.491560f},
    {4.223066f, -6.234733f},
    {17.895453f, -7.265024f},
    {2.587456f, 0.067517f},
    {1.117939f, -7.685521f},
    {-3.816414f, -4.352472f},
    {-3.756460f, 0.495490f},
    {-2.458224f, -4.153172f},
    {-0.229245f, -0.961483f},
    {-2.240066f, -2.293610f},
};

#endif /* REF_WIND_H */
