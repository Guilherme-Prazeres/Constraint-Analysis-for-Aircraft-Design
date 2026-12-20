"""
Gera a figura para relatório técnico (diagrama de restrições P/W x W/S +
tabelas de parâmetros de entrada e resultados).

É chamada pelo botão "Save Report (PNG)" do DiagramOfConstraints
(save_report_figure). Também funciona pela linha de comando, a partir de um
JSON exportado por versões anteriores do app:
    python ReportFigure.py <arquivo.json> [saida.png]

A figura não tem título: a legenda/caption fica no corpo do relatório.
"""
import sys
import json
from dataclasses import fields, asdict
from pathlib import Path

import numpy as np
from matplotlib.ticker import FuncFormatter
import matplotlib
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

from DesignParameters import (Aeronave, Config, GeometriaConfig, PesoConfig,
                              AerodinamicaConfig, PerformanceConfig)
from AuxiliaryFunctions import compute_constraint_curves


# --- Estilo -----------------------------------------------------------------
INK = "#0b0b0b"          # texto principal
INK_2 = "#52514e"        # texto secundário / marcas neutras
MUTED = "#8a8984"
GRID = "#e4e3df"
INFEASIBLE = "#eeede9"   # região inviável

# Cores categóricas (validadas todos-os-pares p/ daltonismo: azul, laranja, água).
# As demais curvas usam tinta neutra; todas têm traço próprio (leitura em P&B).
SERIES = [
    # chave       rótulo                              cor        traço                   espessura
    ("takeoff",   "Corrida de decolagem",             "#eb6834", "-",                    2.0),
    ("cruise",    "Cruzeiro",                         "#2a78d6", (0, (6, 2)),            1.6),
    ("climb",     "Subida",                           "#1baf7a", (0, (3, 1.5)),          1.8),
    ("turn",      "Curva sustentada",                 INK_2,     (0, (8, 2, 1.5, 2)),    1.4),
    ("endurance", "Autonomia (potência de espera)",   INK,       (0, (1, 1.6)),          1.6),
]

WS_MAX = 80.0   # kg/m²  (mesma escala do app)
PW_MAX = 0.35  # kW/kg

# Aplicado só durante a geração da figura (rc_context), para não alterar o app.
STYLE = {
    "font.family": "sans-serif",
    "font.sans-serif": ["Arial", "DejaVu Sans"],
    "mathtext.fontset": "custom",
    "mathtext.rm": "Arial",
    "mathtext.it": "Arial:italic",
    "mathtext.bf": "Arial:bold",
    "font.size": 8.5,
    "axes.edgecolor": INK_2,
    "axes.labelcolor": INK,
    "xtick.color": INK_2,
    "ytick.color": INK_2,
    "hatch.linewidth": 0.6,
}


def br(value, decimals):
    """Número com vírgula decimal (padrão brasileiro)."""
    return f"{value:,.{decimals}f}".replace(",", "X").replace(".", ",").replace("X", ".")


# --- Dados salvos (PNG com metadados ou JSON) ----------------------------------
PNG_DATA_KEY = "ConstraintDiagramData"   # chave do bloco de texto embutido no PNG


def saved_data(config, point):
    """Dados que permitem recarregar a sessão (mesmo formato dos JSONs antigos)."""
    return {"input_parameters": asdict(config), "selected_design_point": dict(point)}


def read_saved_data(path):
    """
    Lê os dados salvos nos metadados de um PNG gerado pelo app.
    Retorna o dict com 'input_parameters' e 'selected_design_point'.
    """
    from PIL import Image
    try:
        with Image.open(path) as img:
            text = img.info.get(PNG_DATA_KEY)
    except OSError:
        raise ValueError("Not a valid image file.")
    if not text:
        raise ValueError("This image has no Constraint Diagram data "
                         "(only reports saved by this version of the app can be loaded).")
    data = json.loads(text)
    if "input_parameters" not in data:
        raise ValueError("File has no 'input_parameters'.")
    return data


def apply_inputs(config, input_parameters):
    """
    Copia os valores salvos para um Config existente (in-place).
    Retorna (ignorados, faltando): chaves do arquivo que não existem mais no app e
    inputs do app que o arquivo não tinha (ficam com o valor atual).
    """
    ignored, missing = [], []
    for group in ("geo", "peso", "aero", "perf"):
        obj = getattr(config, group)
        values = input_parameters.get(group, {})
        known = {f.name: f for f in fields(obj)}
        for name, value in values.items():
            if name not in known:
                ignored.append(name)
                continue
            current = getattr(obj, name)
            setattr(obj, name, type(current)(value))
        missing += [n for n in known if n not in values]
    return ignored, missing


# --- Leitura do JSON ----------------------------------------------------------
def load_airplane(data):
    """Reconstrói Config/Aeronave a partir de 'input_parameters' (ignora chaves desconhecidas)."""
    def build(cls, values):
        known = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in values.items() if k in known})

    inp = data["input_parameters"]
    config = Config(
        geo=build(GeometriaConfig, inp.get("geo", {})),
        peso=build(PesoConfig, inp.get("peso", {})),
        aero=build(AerodinamicaConfig, inp.get("aero", {})),
        perf=build(PerformanceConfig, inp.get("perf", {})),
    )
    return Aeronave(config)


def design_point(data):
    """Lê o ponto de projeto do JSON. Retorna dict {chave: float} (vazio se não houver)."""
    point = {}
    for key, text in data.get("selected_design_point", {}).items():
        try:
            point[key] = float(str(text).replace(",", "."))
        except ValueError:
            pass
    # JSONs antigos guardavam P [kW] em vez de P/W
    if "P/W [kW/kg]" not in point and "P [kW]" in point:
        mtow = data["input_parameters"]["peso"]["maxGrossWeight_kg"]
        point["P/W [kW/kg]"] = point["P [kW]"] / mtow
    return point


# --- Diagrama -------------------------------------------------------------------
def draw_diagram(ax, airplane, point):
    c = dict(compute_constraint_curves(airplane, WS_MAX, Resolution=400))
    ws = np.asarray(c["WS_kgm2"])
    # Carga de potência P/W [kW/kg] = P_SL [kW] / MTOW [kg]
    mtow = airplane.config.peso.maxGrossWeight_kg
    for key, *_ in SERIES:
        c[key] = np.asarray(c[key]) / mtow

    envelope = np.max([c[key] for key, *_ in SERIES], axis=0)
    ws_limit = min(c["WS_stall_kgm2"], WS_MAX)

    # Regiões inviáveis
    ax.fill_between(ws, 0, envelope, color=INFEASIBLE, lw=0, zorder=0)
    ax.axvspan(c["WS_stall_kgm2"], WS_MAX, facecolor=INFEASIBLE, edgecolor=MUTED,
               hatch="////", lw=0, zorder=0)
    # W/S ótima de autonomia: referência, não limite
    if c["WS_endurance_kgm2"] < WS_MAX:
        ax.axvline(c["WS_endurance_kgm2"], color=INK, ls=(0, (4, 2, 1, 2)), lw=1.2, zorder=3)

    # Curvas de restrição
    handles = []
    for key, label, color, ls, lw in SERIES:
        ax.plot(ws, c[key], color=color, ls=ls, lw=lw, zorder=3, solid_capstyle="round")
        handles.append(Line2D([], [], color=color, ls=ls, lw=lw, label=label))

    ax.axvline(c["WS_stall_kgm2"], color=INK_2, lw=1.4, zorder=3)
    handles.append(Patch(facecolor=INFEASIBLE, edgecolor=MUTED, hatch="////",
                         label="Limite de estol no pouso"))
    if c["WS_endurance_kgm2"] < WS_MAX:
        handles.append(Line2D([], [], color=INK, ls=(0, (4, 2, 1, 2)), lw=1.2,
                              label="$W/S$ de máxima autonomia"))
    handles.append(Patch(facecolor=INFEASIBLE, edgecolor="none", label="Região inviável"))

    # Rótulo da região viável
    x_lab = 0.6 * ws_limit
    ws_opt = c["WS_endurance_kgm2"]
    if abs(x_lab - ws_opt) < 7 and ws_opt < ws_limit:   # não deixar a reta cortar o rótulo
        x_lab = (ws_opt + ws_limit) / 2 if ws_limit - ws_opt > 14 else ws_opt / 2
    y_env = np.interp(x_lab, ws, envelope)
    if y_env < PW_MAX * 0.8:
        ax.text(x_lab, y_env + 0.75 * (PW_MAX - y_env), "Região viável", color=INK_2,
                ha="center", va="center", fontsize=9, style="italic", zorder=4)

    # Ponto de projeto
    x_p = point.get("W/S [kg/m²]")
    y_p = point.get("P/W [kW/kg]")
    if x_p is not None and y_p is not None:
        ax.plot(x_p, y_p, "o", ms=8, mfc=INK, mec="white", mew=2, zorder=6)
        ax.annotate(f"Ponto de projeto\n{br(x_p, 1)} kg/m²  ·  {br(y_p, 3)} kW/kg",
                    xy=(x_p, y_p), xytext=(-25, 45), textcoords="offset points",
                    ha="right", va="bottom", fontsize=8.5, color=INK,
                    arrowprops=dict(arrowstyle="-", color=INK_2, lw=0.8,
                                    shrinkA=2, shrinkB=5),
                    bbox=dict(boxstyle="round,pad=0.3", fc="white", ec=GRID, lw=0.8),
                    zorder=7)
        handles.append(Line2D([], [], marker="o", ls="", ms=7, mfc=INK, mec="white",
                              mew=1.5, label="Ponto de projeto"))

    ax.set_xlim(0, WS_MAX)
    ax.set_ylim(0, PW_MAX)
    ax.set_xticks(np.arange(0, WS_MAX + 1, 10))
    ax.set_yticks(np.arange(0, PW_MAX + 1e-9, 0.05))
    ax.yaxis.set_major_formatter(FuncFormatter(lambda v, _: br(v, 2)))
    ax.grid(True, color=GRID, lw=0.6, zorder=0)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.set_xlabel("Carga alar, $W/S$ [kg/m²]")
    ax.set_ylabel("Carga de potência, $P/W$ [kW/kg]")
    return handles, c


# --- Tabelas --------------------------------------------------------------------
def draw_table(ax, header, rows, row_h_in):
    """
    Tabela estilo 'booktabs' (só filetes horizontais).
    rows: lista de ("group", texto) ou ("row", nome, valor_formatado, unidade).
    """
    ax.axis("off")
    fig_h_in = ax.figure.get_figheight() * ax.get_position().height
    dy = row_h_in / fig_h_in
    x_name, x_val, x_unit = 0.0, 0.83, 0.86

    def rule(y, lw):
        ax.plot([0, 1], [y, y], color=INK, lw=lw, transform=ax.transAxes, clip_on=False)

    y = 1.0
    rule(y, 1.0)
    y -= dy
    for x, text, ha in ((x_name, header, "left"), (x_val, "Valor", "right"), (x_unit, "Unid.", "left")):
        ax.text(x, y + dy / 2, text, ha=ha, va="center", fontweight="bold",
                color=INK, transform=ax.transAxes)
    rule(y, 0.6)

    for i, row in enumerate(rows):
        if row[0] == "group":
            y -= dy * (1.15 if i else 1.05)
            ax.text(x_name, y + dy / 2, row[1], ha="left", va="center", color=INK_2,
                    fontweight="bold", fontsize=7.8, transform=ax.transAxes)
        else:
            _, name, value, unit = row
            y -= dy
            ax.text(x_name + 0.02, y + dy / 2, name, ha="left", va="center", color=INK,
                    transform=ax.transAxes)
            ax.text(x_val, y + dy / 2, value, ha="right", va="center", color=INK,
                    transform=ax.transAxes)
            ax.text(x_unit, y + dy / 2, unit, ha="left", va="center", color=INK_2,
                    transform=ax.transAxes)
    y -= dy * 0.25
    rule(y, 1.0)


def input_rows(a):
    g, w, ae, p = a.config.geo, a.config.peso, a.config.aero, a.config.perf
    R = lambda name, v, d, unit: ("row", name, br(v, d), unit)
    return [
        ("group", "Geometria e peso"),
        R("Alongamento, $AR$", g.AR_, 1, "–"),
        R("Massa máxima de decolagem, $m_{TO}$", w.maxGrossWeight_kg, 1, "kg"),
        ("group", "Aerodinâmica"),
        R("Coef. de arrasto parasita, $C_{D_0}$", ae.CDmin_, 4, "–"),
        R("$C_L$ na corrida de decolagem, $C_{L,TO}$", ae.CLTO_, 2, "–"),
        R("$C_{L,max}$ na decolagem", ae.CLmaxTO_, 2, "–"),
        R("$C_D$ na corrida de decolagem, $C_{D,TO}$", ae.CDTO_, 4, "–"),
        R("$C_{L,max}$ na aproximação", ae.CLmaxApproach_, 2, "–"),
        ("group", "Propulsão"),
        R("Eficiência da hélice, $\\eta_p$", p.PropEff_, 2, "–"),
        ("group", "Decolagem"),
        R("Corrida no solo, $S_G$", p.GroundRunTakeOff_m, 0, "m"),
        R("Fator de saída do solo, $V_{LOF}/V_{S,TO}$", p.LiftOffFactor_, 2, "–"),
        R("Elevação da pista", p.TakeOffElevation_m, 0, "m"),
        R("Coef. de atrito de rolamento, $\\mu$", p.muTO_, 2, "–"),
        ("group", "Subida"),
        R("Razão de subida, $ROC$", p.RateOfClimb_mps, 1, "m/s"),
        R("Altitude de exigência da $ROC$", p.ROCAlt_m, 0, "m"),
        R("Teto de serviço", p.ServiceCeiling_m, 0, "m"),
        ("group", "Cruzeiro e curva"),
        R("Velocidade de cruzeiro, $V_C$", p.CruisingSpeed_mps, 1, "m/s"),
        R("Altitude de cruzeiro", p.CruisingAlt_m, 0, "m"),
        R("Ângulo de inclinação na curva, $\\phi$", p.angleOfBank_deg, 0, "°"),
        ("group", "Autonomia"),
        R("Autonomia exigida, $E$", p.Endurance_h, 1, "h"),
        R("Altitude de espera", p.LoiterAlt_m, 0, "m"),
        R("Velocidade de espera, $V_E$", p.LoiterSpeed_mps, 1, "m/s"),
        R("Fração de combustível, $W_f\\,/\\,W_0$", p.EnduranceFuelFraction_, 2, "–"),
        ("group", "Pouso"),
        R("Corrida de pouso, $S_L$", p.GroundrunLanding_m, 0, "m"),
    ]


def output_rows(a, point, curves):
    R = lambda name, v, d, unit: ("row", name, br(v, d), unit)
    rows = []
    point_rows = [
        ("W/S [kg/m²]", "Carga alar, $W/S$", 2, "kg/m²"),
        ("P/W [kW/kg]", "Carga de potência, $P/W$", 4, "kW/kg"),
        ("P [kW]","Potência no nível do mar, $P_{SL}$", 2, "kW"),
        ("P [HP]", "", 2, "hp"),   # mesma potência, em hp
        ("S_wing [m²]", "Área da asa, $S$", 2, "m²"),
        ("Wingspan [m]", "Envergadura, $b$", 2, "m"),
        ("Stall Speed [m/s]", "Velocidade de estol (pouso), $V_S$", 2, "m/s"),
        ("Lift-off Speed [m/s]", "Velocidade de saída do solo, $V_{LOF}$", 2, "m/s"),
        ("Loiter CL", "$C_L$ no início da espera", 3, "–"),
        ("Loiter L/D", "$L/D$ no início da espera", 2, "–"),
        ("Required BSFC [g/kWh]", "BSFC máximo admissível", 0, "g/kWh"),
        ("Time to Service Ceiling [s]", "Tempo até o teto de serviço", 0, "s"),
    ]
    present = [r for r in point_rows if r[0] in point]
    if present:
        rows.append(("group", "Ponto de projeto"))
        rows += [R(name, point[key], d, unit) for key, name, d, unit in present]

    rows += [
        ("group", "Grandezas derivadas"),
        R("Fator de Oswald, $e_0$", a.oswaldFactor_e0, 3, "–"),
        R("Fator de arrasto induzido, $k$", a.inducedDragFactor_k, 4, "–"),
        R("Fator de carga na curva, $n$", a.loadFactorTurn_n, 2, "–"),
        R("$(L/D)_{max}$", a.LDmax_, 2, "–"),
        R("$C_L$ ótimo no início da espera", a.EnduranceCLopt_, 3, "–"),
        R("$W/S$ máx. – estol no pouso", curves["WS_stall_kgm2"], 1, "kg/m²"),
        R("$W/S$ de máxima autonomia", curves["WS_endurance_kgm2"], 1, "kg/m²"),
    ]
    return rows


# --- Verificação de consistência ---------------------------------------------
def check_consistency(data, airplane):
    """Avisa se as propriedades salvas no JSON não batem com o recálculo a partir das entradas."""
    saved = data.get("calculated_properties", {})
    for name, value in saved.items():
        if not isinstance(value, (int, float)):
            continue
        current = getattr(airplane, name, None)
        if isinstance(current, (int, float)) and not np.isclose(current, value, rtol=1e-6):
            print(f"AVISO: {name} no JSON = {value}, recalculado = {current}")


def save_report_figure(airplane, point, out_path):
    """
    Salva a figura do relatório.
    point: dict com os valores do ponto de projeto, com as mesmas chaves da tabela
           "Selected Design Point" do app (ex.: "W/S [kg/m²]", "P/W [kW/kg]").
    """
    with matplotlib.rc_context(STYLE):
        # Layout em polegadas (altura total H): diagrama, legenda, tabelas
        H = 10.8
        fig = Figure(figsize=(7.0, H), facecolor="white")
        ax = fig.add_axes([0.095, 6.70 / H, 0.875, 3.95 / H])
        handles, curves = draw_diagram(ax, airplane, point)
        fig.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, 6.15 / H),
                   ncol=3, frameon=False, fontsize=8, handlelength=3.2, columnspacing=1.6)

        row_h = 0.158  # polegadas
        table_rect = (0.15 / H, 5.2 / H)   # (base, altura)
        draw_table(fig.add_axes([0.035, *table_rect[:1], 0.50, table_rect[1]]),
                   "Parâmetro de entrada", input_rows(airplane), row_h)
        draw_table(fig.add_axes([0.565, *table_rect[:1], 0.405, table_rect[1]]),
                   "Resultado", output_rows(airplane, point, curves), row_h)

        # Inputs + ponto de projeto embutidos no PNG (texto invisível) -> botão Load
        meta = {PNG_DATA_KEY: json.dumps(saved_data(airplane.config, point))}
        fig.savefig(out_path, dpi=300, facecolor="white", metadata=meta)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    json_path = Path(sys.argv[1])
    out_path = Path(sys.argv[2]) if len(sys.argv) > 2 else json_path.with_suffix(".png")

    data = json.loads(json_path.read_text(encoding="utf-8"))
    airplane = load_airplane(data)
    check_consistency(data, airplane)
    save_report_figure(airplane, design_point(data), out_path)
    print(f"Figura salva em: {out_path}")


if __name__ == "__main__":
    main()
