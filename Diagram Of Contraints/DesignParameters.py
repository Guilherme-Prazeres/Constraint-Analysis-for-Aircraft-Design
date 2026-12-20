# Feito por Guilherme Prazeres 
import math
from dataclasses import dataclass, field
from aerocalc import std_atm as ISA

# ---------------------------------------------------------------------------
# PASSO 1: DEFINIR CLASSES DE CONFIGURAÇÃO (INPUTS)
# ---------------------------------------------------------------------------

@dataclass
class GeometriaConfig:
    """Parâmetros Geométricos da Aeronave."""
    AR_: float = 8.0          # Alongamento (Adimensional)

@dataclass
class PesoConfig:
    """Parâmetros de Peso da Aeronave."""
    maxGrossWeight_kg: float = 40.0

@dataclass
class AerodinamicaConfig:
    """Parâmetros Aerodinâmicos Fundamentais."""
    CDmin_: float = 0.0418    # Coeficiente de arrasto parasita mínimo
    CLTO_: float = 0.97       # CL durante a corrida no solo (atitude de rolagem)
    CLmaxTO_: float = 1.4     # CL máximo na configuração de decolagem (define V_stall,TO)
    CDTO_: float = 0.0898     # CD na decolagem
    CLmaxApproach_: float = 1.6 # CL máximo na aproximação (pouso)

@dataclass
class PerformanceConfig:
    """Requisitos de Performance."""
    # Geral
    PropEff_: float = 0.6            # Eficiência da hélice (eta_p)
    ServiceCeiling_m: float = 120.0  # Teto de serviço (alvo)

    # Decolagem
    GroundRunTakeOff_m: float = 250.0
    LiftOffFactor_: float = 1.1      # V_LOF = fator * V_stall,TO (tipicamente 1.1 a 1.2)
    TakeOffElevation_m: float = 0.0
    muTO_: float = 0.17              # Coef. atrito solo (Rolling resistance)

    # Cruzeiro
    CruisingAlt_m: float = 120.0
    CruisingSpeed_mps: float = 30.0

    # Subida
    RateOfClimb_mps: float = 3.0     # ROC ao nível do mar exigida
    ROCAlt_m: float = 0.0            # Altitude onde se exige essa ROC

    # Curva
    angleOfBank_deg: float = 35.0

    # Autonomia (Endurance / Loiter)
    # Espera com V e altitude constantes
    Endurance_h: float = 2.0             # Autonomia exigida
    LoiterAlt_m: float = 120.0           # Altitude de espera (constante)
    LoiterSpeed_mps: float = 20.0        # Velocidade de espera (constante)
    EnduranceFuelFraction_: float = 0.10 # Fração do MTOW queimada no segmento (W_comb / W0)

    # Pouso
    GroundrunLanding_m: float = 250.0
    StallReserveFactor_: float = 1.1 # Margem acima do estol (Ex: 1.1 * Vstall)
    TopOfFinalApproach_m: float = 15.24  # 50 ft (obstáculo padrão FAR-23)

@dataclass
class Config:
    """Agregador de todas as configurações de design."""
    geo: GeometriaConfig = field(default_factory=GeometriaConfig)
    peso: PesoConfig = field(default_factory=PesoConfig)
    aero: AerodinamicaConfig = field(default_factory=AerodinamicaConfig)
    perf: PerformanceConfig = field(default_factory=PerformanceConfig)


# ---------------------------------------------------------------------------
# PASSO 2: CLASSE PRINCIPAL "AERONAVE"
# ---------------------------------------------------------------------------

class Aeronave:
    """
    Classe principal que representa a aeronave.
    Calcula propriedades físicas e de performance baseadas na configuração.
    """
    def __init__(self, config: Config):
        self._config = config
    
    @property
    def config(self) -> Config:
        return self._config

    # --- Propriedades Atmosféricas (Helpers) ---
    def _get_density(self, altitude_m: float) -> float:
        """Helper interno para pegar densidade do aerocalc."""
        return ISA.alt2density(altitude_m, density_units='kg/m**3', alt_units='m')

    @property
    def SeaLevelDens_kgm3(self) -> float:
        return self._get_density(0)

    @property
    def TakeOffDens_kgm3(self) -> float:
        return self._get_density(self.config.perf.TakeOffElevation_m)

    @property
    def CruisingAltDens_kgm3(self) -> float:
        return self._get_density(self.config.perf.CruisingAlt_m)
        
    @property
    def ClimbAltDens_kgm3(self) -> float:
        return self._get_density(self.config.perf.ROCAlt_m)
    
    @property
    def ApproachDens_kgm3(self) -> float:
        return self._get_density(self.config.perf.TopOfFinalApproach_m)

    @property
    def LoiterDens_kgm3(self) -> float:
        return self._get_density(self.config.perf.LoiterAlt_m)

    # --- Motor / Potência ---
    def get_engine_power_drop(self, altitude_m: float) -> float:
        """
        Retorna o fator de queda de potência (Gagg-Farrar) para motor a pistão.
        Fator = (Power_Alt / Power_SL)
        """
        sigma = self._get_density(altitude_m) / self.SeaLevelDens_kgm3
        # Modelo Gagg-Farrar
        factor = (1.132 * sigma) - 0.132
        return max(0.0, factor)

    # --- Aerodinâmica ---
    @property
    def oswaldFactor_e0(self) -> float:
        # Estimativa Raymer (Cap 12) para asas retas
        return 1.78 * (1 - 0.045 * self.config.geo.AR_**0.68) - 0.64
    
    @property
    def inducedDragFactor_k(self) -> float:
        return 1.0 / (math.pi * self.config.geo.AR_ * self.oswaldFactor_e0)
    
    # --- Pressões Dinâmicas (q) ---
    @property
    def q_Cruise_pa(self) -> float:
        return 0.5 * self.CruisingAltDens_kgm3 * (self.config.perf.CruisingSpeed_mps**2)

    @property
    def q_Climb_pa(self) -> float:
        return 0.5 * self.ClimbAltDens_kgm3 * (self.ClimbSpeed_mps**2)
        
    # --- Decolagem (dependem de W/S) ---
    def StallSpeedTakeOff_mps(self, ws_pa: float) -> float:
        """V_stall,TO = sqrt(2 (W/S) / (rho_TO * CLmax_TO))."""
        return math.sqrt(2.0 * ws_pa / (self.TakeOffDens_kgm3 * self.config.aero.CLmaxTO_))

    def LiftOffSpeed_mps(self, ws_pa: float) -> float:
        """V_LOF = fator * V_stall,TO."""
        return self.config.perf.LiftOffFactor_ * self.StallSpeedTakeOff_mps(ws_pa)

    @property
    def q_Approach_pa(self) -> float:
        return 0.5 * self.ApproachDens_kgm3 * (self.ApproachSpeed_mps**2)

    # --- Performance Calculada ---
    @property
    def ClimbSpeed_mps(self) -> float:
        # Estimativa: V_climb geralmente é ~80% da V_cruzeiro ou calculada para L/D max
        return self.config.perf.CruisingSpeed_mps * 0.8
        
    @property
    def loadFactorTurn_n(self) -> float:
        # Fator de carga n = 1/cos(phi)
        rad = math.radians(self.config.perf.angleOfBank_deg)
        return 1.0 / math.cos(rad)
        
    @property
    def TimeToServiceCeiling_sec(self) -> float:
        """
        Calcula tempo de subida usando método da 'Razão de Subida Média'.
        Considera que no Teto de Serviço a ROC é 0.5 m/s (100 ft/min).
        """
        roc_sl = self.config.perf.RateOfClimb_mps
        roc_service_ceiling = 0.5 # Definição padrão de teto de serviço
        target_alt = self.config.perf.ServiceCeiling_m
        
        # Evita divisão por zero se ROC for muito baixa
        if roc_sl <= roc_service_ceiling:
            return 9999.0 
            
        # Média linear da ROC durante a subida
        roc_avg = (roc_sl + roc_service_ceiling) / 2.0
        
        return target_alt / roc_avg

    @property
    def StallSpeedLanding_mps(self) -> float:
        """
        Estima V_stall necessária para pousar na distância especificada.
        Baseado em Gudmundsson (Eq 17-30 reformulada para SI).
        S_g_m = 0.5136 * (V_stall_knots^2) / 3.281
        Isolando V_stall em m/s:
        """
        s_g_m = self.config.perf.GroundrunLanding_m
        
        # Constantes derivadas da conversão de unidades da equacao original (Knots/Ft -> m/s / m)
        # V_stall (m/s) ~= sqrt( S_g(m) / 0.083 ) aproximadamente.
        # Cálculo exato reverso:
        s_g_ft = s_g_m * 3.28084
        v_stall_kts = math.sqrt(s_g_ft / 0.5136)
        v_stall_mps = v_stall_kts * 0.514444
        
        return v_stall_mps

    @property
    def ApproachSpeed_mps(self) -> float:
        return self.StallSpeedLanding_mps * self.config.perf.StallReserveFactor_

    # --- Autonomia (Endurance) - V e altitude constantes ---
    @property
    def q_Loiter_pa(self) -> float:
        return 0.5 * self.LoiterDens_kgm3 * self.config.perf.LoiterSpeed_mps**2

    @property
    def EnduranceCLopt_(self) -> float:
        """
        CL no início da espera que maximiza a autonomia com V e altitude constantes.
        Maximizando atan(a*CL0) - atan(a*CL0*(1-ff)) em CL0:
            CL0 = sqrt(CD0/k) / sqrt(1 - ff)
        (a média geométrica de CL0 e CL1 é o CL de (L/D)max).
        """
        ff = min(max(self.config.perf.EnduranceFuelFraction_, 0.0), 0.99)
        return math.sqrt(self.config.aero.CDmin_ / self.inducedDragFactor_k) / math.sqrt(1.0 - ff)

    @property
    def EnduranceOptWingLoading_Pa(self) -> float:
        """W/S [Pa] de máxima autonomia (máximo BSFC admissível) com V e altitude constantes."""
        return self.q_Loiter_pa * self.EnduranceCLopt_

    @property
    def LDmax_(self) -> float:
        return 0.5 / math.sqrt(self.config.aero.CDmin_ * self.inducedDragFactor_k)

    def LoiterCL(self, ws_pa: float) -> float:
        """CL no início da espera (W = W0) para uma dada W/S [Pa]."""
        return ws_pa / self.q_Loiter_pa

    def LoiterLD(self, ws_pa: float) -> float:
        """L/D no início da espera."""
        cl = self.LoiterCL(ws_pa)
        return cl / (self.config.aero.CDmin_ + self.inducedDragFactor_k * cl**2)

    def RequiredBSFC_gkWh(self, ws_pa: float) -> float:
        """
        Maior BSFC [g/kWh] com que a fração de combustível dada cumpre a autonomia exigida,
        voando com V e altitude constantes (CL cai à medida que o combustível queima).

        dE = -(eta_p / (c*g*V)) * (L/D) * dW/W,   CL = W/(q S)  ->  dW/W = dCL/CL
        E  = eta_p / (c*g*V) * 1/sqrt(k*CD0) * [atan(CL0*a) - atan(CL1*a)],  a = sqrt(k/CD0)
        Isolando c [kg/J]; BSFC [g/kWh] = c * 3.6e9.
        """
        perf = self.config.perf
        E_s = perf.Endurance_h * 3600.0
        if ws_pa <= 0 or E_s <= 0:
            return 0.0
        cd0, k = self.config.aero.CDmin_, self.inducedDragFactor_k
        ff = min(max(perf.EnduranceFuelFraction_, 0.0), 0.99)
        a = math.sqrt(k / cd0)
        cl0 = self.LoiterCL(ws_pa)
        cl1 = cl0 * (1.0 - ff)
        integral = (math.atan(cl0 * a) - math.atan(cl1 * a)) / math.sqrt(k * cd0)
        c_kgJ = perf.PropEff_ * integral / (9.81 * perf.LoiterSpeed_mps * E_s)
        return c_kgJ * 3.6e9


    # --- Método de Resumo ---
    def resume(self):
        """Imprime um resumo completo dos parâmetros."""
        print("=============== RESUMO DOS PARÂMETROS DA AERONAVE ===============")
        
        def print_section(name, obj):
            print(f"\n--- {name} ---")
            for k, v in obj.__dict__.items():
                print(f"{k:35}: {v}")

        print_section("Geometria", self.config.geo)
        print_section("Peso", self.config.peso)
        print_section("Aerodinâmica", self.config.aero)
        print_section("Performance (Inputs)", self.config.perf)
        
        print("\n--- Resultados Calculados ---")
        print(f"{'Fator de Oswald (e0)':45}: {self.oswaldFactor_e0:.4f}")
        print(f"{'Razão de Subida Média (m/s)':45}: {(self.config.perf.RateOfClimb_mps + 0.5)/2:.2f}")
        print(f"{'Tempo ao Teto (s)':45}: {self.TimeToServiceCeiling_sec:.1f}")
        print(f"{'Vel. Estol Pouso (m/s)':45}: {self.StallSpeedLanding_mps:.2f}")
        print(f"{'Vel. Aproximação (m/s)':45}: {self.ApproachSpeed_mps:.2f}")
        print(f"{'Densidade Cruzeiro (kg/m³)':45}: {self.CruisingAltDens_kgm3:.4f}")
        print(f"{'CL ótimo no início da espera':45}: {self.EnduranceCLopt_:.3f}")
        print(f"{'(L/D)max':45}: {self.LDmax_:.2f}")
        print(f"{'W/S ótima p/ Autonomia (kg/m²)':45}: {self.EnduranceOptWingLoading_Pa / 9.81:.1f}")
        
        print("\n=================================================================")