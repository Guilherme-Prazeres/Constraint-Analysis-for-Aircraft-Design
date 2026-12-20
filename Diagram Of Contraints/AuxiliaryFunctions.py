import numpy as np
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon


def compute_constraint_curves(airplane, WSmax_kgm2=80, Resolution=200):
    """
    Computes every constraint of the diagram for an instance of Aeronave.
    Shared by the GUI and the report generator so both always plot the same thing.

    Returns a dict with:
        WS_kgm2                     x-axis [kg/m²]
        cruise, climb, turn,
        takeoff, endurance          sea-level rated power required [kW] for each W/S
        WS_stall_kgm2               max W/S from the landing stall speed
        WS_endurance_kgm2           max W/S from the Breguet endurance requirement
    """
    Start_Pa = 1.0    # Avoid W/S = 0
    WS_Pa_List = np.linspace(Start_Pa, WSmax_kgm2 * 9.81, Resolution)

    # --- Fetch Airplane Data ---
    maxGrossWeight_kg = airplane.config.peso.maxGrossWeight_kg
    PropEff = airplane.config.perf.PropEff_

    CDmin = airplane.config.aero.CDmin_
    k_factor = airplane.inducedDragFactor_k

    # Densities
    rho_sl = airplane.SeaLevelDens_kgm3
    rho_to = airplane.TakeOffDens_kgm3

    # Altitudes (for engine power lapse)
    alt_cruise = airplane.config.perf.CruisingAlt_m
    alt_climb = airplane.config.perf.ROCAlt_m
    alt_to = airplane.config.perf.TakeOffElevation_m
    alt_loiter = airplane.config.perf.LoiterAlt_m

    # Performance Params
    V_cruise = airplane.config.perf.CruisingSpeed_mps
    q_cruise = airplane.q_Cruise_pa

    ROC = airplane.config.perf.RateOfClimb_mps
    V_climb = airplane.ClimbSpeed_mps
    q_climb = airplane.q_Climb_pa

    # Takeoff Specifics
    S_g = airplane.config.perf.GroundRunTakeOff_m
    CL_to = airplane.config.aero.CLTO_
    CD_to = airplane.config.aero.CDTO_
    mu_to = airplane.config.perf.muTO_

    # Turn
    n_turn = airplane.loadFactorTurn_n

    # --- Helper: Power Required Calculation ---
    def get_P_required_sl_rated(TW_required, V_true, altitude_m):
        """
        Calculates Sea Level Rated Power (kW) required for a specific flight condition.
        1. Calculates Drag/Thrust -> Power Available Required.
        2. Converts to Shaft Power (dividing by prop efficiency).
        3. Converts to Sea Level Rated Power (dividing by altitude power drop factor).
        """
        # Thrust Required (N) = T/W * W
        Thrust_N = TW_required * maxGrossWeight_kg * 9.81

        # Power Shaft Required at Altitude (W) = (Thrust * V) / eta_p
        # Avoid division by zero
        if PropEff <= 0: return 1e6
        P_shaft_alt_W = (Thrust_N * V_true) / PropEff

        # Altitude Derating (Gagg-Farrar)
        power_drop = airplane.get_engine_power_drop(altitude_m)

        if power_drop <= 0.001: power_drop = 0.001 # Safety

        P_shaft_sl_W = P_shaft_alt_W / power_drop
        return P_shaft_sl_W / 1000.0 # Return kW

    # --- 1. Cruise Constraint ---
    def calc_cruise(ws_pa):
        # T/W = q*CDo/(W/S) + k*(W/S)/q
        tw = (q_cruise * CDmin / ws_pa) + (k_factor * ws_pa / q_cruise)
        return get_P_required_sl_rated(tw, V_cruise, alt_cruise)

    P_CR = [calc_cruise(ws) for ws in WS_Pa_List]
    WS_kgm2 = [ws / 9.81 for ws in WS_Pa_List] # Convert x-axis for plotting

    # --- 2. Climb Constraint ---
    def calc_climb(ws_pa):
        # T/W = ROC/V + q*CDo/(W/S) + k*(W/S)/q
        tw = (ROC / V_climb) + \
             (q_climb * CDmin / ws_pa) + \
             (k_factor * ws_pa / q_climb)
        return get_P_required_sl_rated(tw, V_climb, alt_climb)

    P_ROC = [calc_climb(ws) for ws in WS_Pa_List]

    # --- 3. Turn Constraint ---
    def calc_turn(ws_pa):
        # T/W = q*CDo/(W/S) + k*(n^2)*(W/S)/q
        tw = (q_cruise * CDmin / ws_pa) + \
             (k_factor * (n_turn**2) * ws_pa / q_cruise)
        return get_P_required_sl_rated(tw, V_cruise, alt_cruise)

    P_CVT = [calc_turn(ws) for ws in WS_Pa_List]

    # --- 4. Takeoff Constraint (DYNAMIC V_LOF) ---
    # V_LOF is calculated specifically for each W/S.
    P_GR = []
    for ws_pa in WS_Pa_List:
        # 1-2. V_LOF = k * V_stall,TO, with V_stall,TO from CLmax in T/O configuration
        #      (CL_to below is the ground-roll CL, used only in the drag/friction terms)
        v_lof = airplane.LiftOffSpeed_mps(ws_pa)

        # 3. T/W for Ground Roll (Gudmundsson/Roskam approx)
        # T/W = (V_lof^2)/(2*g*S_g) + q*CD/(W/S) + mu*(1 - q*CL/(W/S))
        # with q evaluated at V_lof/sqrt(2) (average energy).
        v_avg = v_lof / 1.414
        q_avg = 0.5 * rho_to * (v_avg**2)

        term_accel = (v_lof**2) / (2 * 9.81 * S_g)
        term_aero = (q_avg * CD_to / ws_pa)
        term_fric = mu_to * (1 - (q_avg * CL_to / ws_pa))

        tw_to = term_accel + term_aero + term_fric

        # 4. Power Required, sized at the most demanding point (V_lof).
        P_GR.append(get_P_required_sl_rated(tw_to, v_lof, alt_to))

    # --- 5. Stall/Approach Limit (Vertical Line) ---
    # W/S <= 0.5 * rho * V_stall_req^2 * CL_max
    V_stall_req = airplane.StallSpeedLanding_mps
    WS_stall_Pa = 0.5 * rho_sl * (V_stall_req**2) * airplane.config.aero.CLmaxApproach_

    # --- 6. Endurance (Loiter) Constraint ---
    # (a) Power: aircraft loiters at its best-endurance CL (max CL^1.5/CD for
    #     propeller), so loiter speed scales with W/S: V_E = sqrt(2(W/S)/(rho*CL_E)).
    #     T/W = D/W = CD_E/CL_E
    tw_end = airplane.EnduranceCD_ / airplane.EnduranceCL_
    P_END = [get_P_required_sl_rated(tw_end, airplane.LoiterSpeed_mps(ws), alt_loiter)
             for ws in WS_Pa_List]

    # (b) Wing loading: Breguet endurance E ~ 1/sqrt(W/S), so the required
    #     endurance (for the given fuel fraction / BSFC) caps W/S (vertical line).
    WS_end_kgm2 = airplane.EnduranceMaxWingLoading_Pa / 9.81

    return {
        "WS_kgm2": WS_kgm2,
        "cruise": P_CR,
        "climb": P_ROC,
        "turn": P_CVT,
        "takeoff": P_GR,
        "endurance": P_END,
        "WS_stall_kgm2": WS_stall_Pa / 9.81,
        "WS_endurance_kgm2": WS_end_kgm2,
    }

def ConstraintPoly(WSl, TWl, Col, al):
    W = WSl.copy()
    T = TWl.copy()
    W.append(W[-1])
    T.append(0)
    W.append(W[0])
    T.append(0)
    W.append(0)
    T.append(T[-2])
    zp = list(zip(W, T))
    pa = Polygon(zp, closed=True, color=Col, alpha=al)
    return pa

