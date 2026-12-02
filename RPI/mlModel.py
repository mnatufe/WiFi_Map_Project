#Version 1.1.0
#Infer RSSI between measured positions for more granular mapping of WiFi signal strength in a given area,
#infer the best permanent placement of the WiFi access point, and draw a heat map.
#Input CSV columns: x, y, avg_rssi, rssi_ESP32_1..3, timestamp (unix seconds).
#Only x, y and avg_rssi are used for modelling; the other columns are kept untouched for debugging/analysis.
import os
import sys
import numpy as np
import pandas as pd
from scipy.optimize import least_squares
from scipy.ndimage import binary_fill_holes
import matplotlib
if not os.environ.get('DISPLAY'):
    matplotlib.use('Agg')                  # headless Pi: just save the image
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap

CSV_PATH = sys.argv[1] if len(sys.argv) > 1 else 'position.csv'
HEATMAP_PATH = os.path.splitext(CSV_PATH)[0] + '_heatmap.png'
RSSI_COL = 'avg_rssi'

#Position noise filter (trilaterated positions jump when one ESP32 reading changes)
MAX_SPEED = 0.5            # m/s, fastest the Pi really moves
POS_NOISE = 0.4            # metres, position jitter allowed on top of MAX_SPEED * dt
REACQUIRE = 5              # consecutive mutually-consistent readings needed to accept a new location

STEP_SIZE = 0.10           # metres, spacing of inferred points along each path segment
ROOM_HEIGHT = 2.7          # metres, max height of room (AP mounted at ceiling)
PI_HEIGHT = 1.0            # metres, height of the roaming Pi's antenna
GRID_RES = 0.10            # metres, resolution of AP-placement search
COVERAGE_PCTL = 10         # optimise the signal at this percentile of the area (robust "worst case")
MIN_DIST = 0.5             # metres, avoid log10(0) near the AP

RSSI_RED = -75             # dBm at or below this is full red
RSSI_GREEN = -55           # dBm at or above this is full green (yellow is halfway between)
MAP_RES = 0.05             # metres, pixel size of the rendered heat map
SMOOTH_BW = 0.25           # metres, how far each reading's influence spreads on the map
MAX_GAP = 0.6              # metres, blank out map areas further than this from any surveyed point

df = pd.read_csv(CSV_PATH)
#If this script already ran, drop previously inferred rows / flags so they don't compound
if 'interpolated' in df.columns:
    df = df[~df['interpolated'].astype(bool)].drop(columns='interpolated')
df = df.drop(columns=['position_rejected'], errors='ignore')
df = df.sort_values('timestamp', kind='stable').reset_index(drop=True)
xy_all = df[['x', 'y']].to_numpy(dtype=float)
ts_all = df['timestamp'].to_numpy(dtype=float)


#--- Clean: speed-gate the track to drop position jumps ---
#A reading is accepted if it is reachable from the last accepted reading at MAX_SPEED (+ POS_NOISE).
#If the Pi really did end up somewhere else, REACQUIRE consistent readings in a row there re-start the
#track; a new track segment begins at that point so no fake path is drawn across the jump.
def reachable(i, j):
    dt = max(ts_all[j] - ts_all[i], 0.0)
    return np.hypot(*(xy_all[j] - xy_all[i])) <= MAX_SPEED * dt + POS_NOISE

accepted = np.zeros(len(df), bool)
seg_start = np.zeros(len(df), bool)
last, pending = None, []
for i in range(len(df)):
    if last is not None and reachable(last, i):
        accepted[i], last, pending = True, i, []
        continue
    pending = pending + [i] if pending and reachable(pending[-1], i) else [i]
    if len(pending) >= REACQUIRE:
        accepted[pending] = True
        seg_start[pending[0]] = True
        last, pending = pending[-1], []

clean = df[accepted].reset_index(drop=True)
clean_seg = np.cumsum(seg_start[accepted])
print(f'Position filter: kept {accepted.sum()} of {len(df)} readings, '
      f'{seg_start.sum()} track segment(s)')

xy = clean[['x', 'y']].to_numpy(dtype=float)
rssi = clean[RSSI_COL].to_numpy(dtype=float)


#--- Fit a log-distance path-loss model: RSSI = P0 - 10*n*log10(d) ---
#Unknowns: effective source location (ax, ay), reference power P0 at 1 m, path-loss exponent n
def path_loss(params, pts):
    ax, ay, p0, n = params
    d = np.maximum(np.hypot(pts[:, 0] - ax, pts[:, 1] - ay), MIN_DIST)
    return p0 - 10 * n * np.log10(d)

start = np.r_[xy[np.argmax(rssi)], rssi.max(), 2.5]   # start at the strongest reading
fit = least_squares(lambda p: path_loss(p, xy) - rssi, start, loss='soft_l1', f_scale=3.0,
                    bounds=([-np.inf, -np.inf, -100, 1.5], [np.inf, np.inf, 0, 6]))
ax, ay, p0, n_exp = fit.x
residuals = rssi - path_loss(fit.x, xy)
print(f'Path-loss fit: P0={p0:.1f} dBm, n={n_exp:.2f}, strongest-signal centre at ({ax:.2f}, {ay:.2f}), '
      f'MAE={np.mean(np.abs(residuals)):.2f} dB')


#--- Infer RSSI between consecutive accepted positions (same track segment) and write to CSV ---
#Each inferred value = path-loss prediction + residual linearly blended between the two endpoints,
#so values pass exactly through the measured readings and follow the physics in between.
new_rows = []
for i in range(len(clean) - 1):
    if clean_seg[i] != clean_seg[i + 1]:
        continue                                   # never interpolate across a rejected jump
    seg_len = np.hypot(*(xy[i + 1] - xy[i]))
    n_new = int(seg_len // STEP_SIZE) - (seg_len % STEP_SIZE < 1e-9)   # points strictly inside the segment
    ts0, ts1 = clean.at[i, 'timestamp'], clean.at[i + 1, 'timestamp']
    for k in range(1, n_new + 1):
        t = k / (n_new + 1)
        pt = (1 - t) * xy[i] + t * xy[i + 1]
        pred = path_loss(fit.x, pt[None, :])[0] + (1 - t) * residuals[i] + t * residuals[i + 1]
        new_rows.append({'x': round(pt[0], 2), 'y': round(pt[1], 2), RSSI_COL: round(pred, 1),
                         'timestamp': round(ts0 + t * (ts1 - ts0), 3),
                         'interpolated': True, 'position_rejected': False})

orig = df.assign(interpolated=False, position_rejected=~accepted)   # all readings kept, rejects flagged
dense = (pd.concat([orig, pd.DataFrame(new_rows)], ignore_index=True)
           .sort_values('timestamp', kind='stable')[list(df.columns) + ['interpolated', 'position_rejected']])
dense.to_csv(CSV_PATH, index=False)
print(f'Wrote {len(dense)} rows ({len(new_rows)} inferred, {(~accepted).sum()} flagged position_rejected) '
      f'to {CSV_PATH}')

good = dense[~dense['position_rejected'].astype(bool)]
gp = good[['x', 'y']].to_numpy(float)
gres = good[RSSI_COL].to_numpy(float) - path_loss(fit.x, gp)


#--- Surveyed-area mask: within MAX_GAP of a good point, with enclosed holes filled ---
def surveyed_grid(res):
    gx = np.arange(gp[:, 0].min() - MAX_GAP, gp[:, 0].max() + MAX_GAP + res, res)
    gy = np.arange(gp[:, 1].min() - MAX_GAP, gp[:, 1].max() + MAX_GAP + res, res)
    GX, GY = np.meshgrid(gx, gy)
    cells = np.c_[GX.ravel(), GY.ravel()]
    near = np.zeros(len(cells), bool)
    for j in range(0, len(cells), 2000):           # chunked to keep memory low on a Pi
        c = cells[j:j + 2000]
        d2 = (c[:, None, 0] - gp[None, :, 0])**2 + (c[:, None, 1] - gp[None, :, 1])**2
        near[j:j + 2000] = d2.min(axis=1) <= MAX_GAP**2
    mask = binary_fill_holes(near.reshape(GX.shape))
    return gx, gy, GX, GY, mask


#--- Determine permanent placement of WiFi access point ---
#Candidates and coverage targets are cells of the surveyed area (area-weighted, so places where the Pi
#lingered don't count extra). Pick the spot that maximises the COVERAGE_PCTL-th percentile predicted
#RSSI over the area - a robust worst case that a single far-off reading can't drag around.
_, _, AX, AY, amask = surveyed_grid(GRID_RES)
cells = np.c_[AX[amask], AY[amask]]
dz = ROOM_HEIGHT - PI_HEIGHT
low = np.empty(len(cells))
mean = np.empty(len(cells))
for j in range(0, len(cells), 500):
    c = cells[j:j + 500]
    d = np.sqrt((cells[None, :, 0] - c[:, None, 0])**2 + (cells[None, :, 1] - c[:, None, 1])**2 + dz**2)
    pred = p0 - 10 * n_exp * np.log10(np.maximum(d, MIN_DIST))
    low[j:j + 500] = np.percentile(pred, COVERAGE_PCTL, axis=1)
    mean[j:j + 500] = pred.mean(axis=1)
best = np.lexsort((-mean, -low))[0]

x_position, y_position = cells[best]
z_position = ROOM_HEIGHT
print(f'Recommended AP placement: x={x_position:.2f}, y={y_position:.2f}, z={z_position:.2f} '
      f'({100 - COVERAGE_PCTL}% of area at or above {low[best]:.1f} dBm, mean {mean[best]:.1f} dBm)')


#--- Visual output: heat map of measured + inferred RSSI with AP placement ---
#Each pixel = path-loss prediction + Gaussian-weighted average of nearby residuals, shown only inside
#the surveyed area.
mx, my, GX, GY, mmask = surveyed_grid(MAP_RES)
pix = np.c_[GX[mmask], GY[mmask]]
vals = np.empty(len(pix))
for j in range(0, len(pix), 2000):
    c = pix[j:j + 2000]
    d2 = (c[:, None, 0] - gp[None, :, 0])**2 + (c[:, None, 1] - gp[None, :, 1])**2
    w = np.exp(-d2 / (2 * SMOOTH_BW**2))
    vals[j:j + 2000] = path_loss(fit.x, c) + (w @ gres) / np.maximum(w.sum(axis=1), 1e-12)
GZ = np.full(GX.shape, np.nan)
GZ[mmask] = vals

rssi_cmap = LinearSegmentedColormap.from_list('rssi', ['#c0392b', '#e67e22', '#f1c40f', '#a4c639', '#27ae60'])
rssi_cmap.set_bad('#f2f2f2')               # unsurveyed area

fig, axp = plt.subplots(figsize=(8, 7))
im = axp.imshow(np.ma.masked_invalid(GZ), origin='lower', cmap=rssi_cmap, vmin=RSSI_RED, vmax=RSSI_GREEN,
                extent=(mx[0], mx[-1], my[0], my[-1]), interpolation='bilinear')
cbar = fig.colorbar(im, ax=axp, shrink=0.85, extend='both')
cbar.set_label(f'{RSSI_COL} (dBm)')

axp.scatter(xy[:, 0], xy[:, 1], s=8, c='#222222', alpha=0.5, linewidths=0, label='Measured positions')
axp.scatter([x_position], [y_position], marker='*', s=420, c='#1f4e9c', edgecolors='white',
            linewidths=1.5, zorder=5, label='Recommended AP placement')
axp.annotate(f'AP ({x_position:.2f}, {y_position:.2f}, {z_position:.2f} m)', (x_position, y_position),
             xytext=(10, 10), textcoords='offset points', fontsize=9, color='#1f4e9c', weight='bold')

axp.set_title('WiFi signal strength heat map')
axp.set_xlabel('x (m)')
axp.set_ylabel('y (m)')
axp.set_aspect('equal')
axp.legend(loc='upper left', fontsize=8, framealpha=0.9)
fig.tight_layout()
fig.savefig(HEATMAP_PATH, dpi=150)
print(f'Saved heat map to {HEATMAP_PATH}')
if matplotlib.get_backend().lower() != 'agg':
    plt.show()
