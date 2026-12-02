"""Hız rampası hareket modeli: bir mesafeyi duruştan duruşa uçma süresi (docs/cbba_plan.md C3).

Kaynak: Grøntved vd. 2023, Eq. 7 [G]; kodda birebir aynı [T23 CBBA.py:149-151].
Modelin kaynağı Bähnemann vd. 2021 ve Agarwal & Akella 2022 [G §IV-A].

             ⎧ sqrt( 4·d / a_max ),            d <  d_a
    τ(d)  =  ⎨                                                 d_a = v_max² / a_max
             ⎩ d / v_max  +  v_max / a_max,    d ≥ d_a

d < d_a: İHA azami hıza çıkamadan yarı yolda yavaşlamaya başlar (üçgen hız profili).
d ≥ d_a: hızlanır, v_max'ta sabit gider, yavaşlar (yamuk hız profili). d = d_a'da iki kol eşittir.

Bu modül Gazebo, MAVSDK veya arayüz kütüphanesi import etmez.
"""

import math

from swarm_core.params import A_MAX_MS2, V_MAX_MS


def ramp_distance(v_max=V_MAX_MS, a_max=A_MAX_MS2):
    """d_a = v_max² / a_max: azami hıza çıkıp yeniden durmak için gereken en kısa mesafe."""
    return v_max * v_max / a_max


def ramp_time(d, v_max=V_MAX_MS, a_max=A_MAX_MS2):
    """d metreyi duruştan duruşa uçma süresi, saniye (G Eq. 7)."""
    if d < 0:
        raise ValueError(f"mesafe negatif olamaz: {d}")
    if d < ramp_distance(v_max, a_max):
        return math.sqrt(4.0 * d / a_max)
    return d / v_max + v_max / a_max
