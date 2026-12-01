import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
# Okabe-Ito based, one fixed colour per planner across ALL figures
COL = {'ASEMRA': '#D55E00', 'PSO': '#0072B2', 'GWO': '#009E73', 'WOA': '#CC79A7', 'MRA': '#56B4E9', 'NAVFN': '#E69F00', 'SMAC2D': '#000000',
       'SMACH': '#8C8C8C', 'THETA': '#A6761D', 'EMRA_RAND': '#BCAA00', 'SEED_ONLY': '#44AA99'}
LABEL = {'ASEMRA': 'AS-EMRA', 'EMRA_RAND': 'EMRA-RAND', 'SEED_ONLY': 'Seed-only', 'NAVFN': 'NavFn', 'SMAC2D': 'Smac2D', 'SMACH': 'SmacHybrid', 'THETA': 'Theta*'}
def lab(p): return LABEL.get(p, p)
plt.rcParams.update({'font.size': 8, 'axes.titlesize': 8, 'axes.labelsize': 8, 'legend.fontsize': 7, 'xtick.labelsize': 8, 'ytick.labelsize': 8,
                     'pdf.fonttype': 42, 'ps.fonttype': 42, 'axes.spines.top': False, 'axes.spines.right': False, 'figure.dpi': 100})
W1 = 3.5   # one IEEE column, inches
