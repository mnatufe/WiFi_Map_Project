#Version 0.9.0
#Infer RSSI between measured positions for more granular mapping of WiFi signal strength in a given area
#(Gaussian process regression on top of a log-distance path-loss model),
#infer the best permanent placement of the WiFi access point, and draw a heat map.
#Input CSV columns: x, y, avg_rssi, rssi_ESP32_1..3, timestamp (unix seconds).
#Only x, y and avg_rssi are used for modelling; the other columns are kept untouched for debugging/analysis.
import os
import sys
import numpy as np
import pandas as pd
from scipy.optimize import least_squares
from scipy.ndimage import binary_fill_holes
from sklearn.gaussian_process import GaussianProcessRegressor
from sklearn.gaussian_process.kernels import ConstantKernel, RBF, WhiteKernel
from sklearn.exceptions import ConvergenceWarning
import warnings
warnings.filterwarnings('ignore', category=ConvergenceWarning)   # length scale sitting at the POS_NOISE floor is expected
import matplotlib
if not os.environ.get('DISPLAY'):
    matplotlib.use('Agg')                  # headless Pi: just save the image
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap

CSV_PATH = sys.argv[1] if len(sys.argv) > 1 else 'position.csv'
HEATMAP_PATH = os.path.splitext(CSV_PATH)[0] + '_heatmap.png'
RSSI_COL = 'avg_rssi'

#Position noise filter (trilaterated positions jump when one ESP32 reading changes)
MAX_SPEED = 1.0            # m/s, fastest the Pi really moves
POS_NOISE = 0.4            # metres, position jitter allowed on top of MAX_SPEED * dt
REACQUIRE = 5              # consecutive mutually-consistent readings needed to accept a new location
MEDIAN_NEIGHBOURS = 6      # passing readings nearest in time whose median position replaces a rejected one's

STEP_SIZE = 0.10           # metres, spacing of inferred points along each path segment
ROOM_HEIGHT = 2.7          # metres, max height of room (AP mounted at ceiling)
ANCHORS = {                # ESP32 positions in metres (also mark out the room for AP placement)
    'ESP32_1': (0.0, 0.0),
    'ESP32_2': (0.0, 4.72),    # must match ANCHORS in client_sub.py
    'ESP32_3': (3.95, 0.0),
}
UNCERTAINTY_WEIGHT = 1.0   # prefer well-measured spots: score = predicted RSSI - weight * rssi_std
PLACE_RADIUS = 0.3         # metres, AP may only go within this distance of a measured reading
MIN_DIST = 0.5             # metres, avoid log10(0) near the AP

RSSI_RED = -75             # dBm at or below this is full red
RSSI_GREEN = -55           # dBm at or above this is full green (yellow is halfway between)
MAP_RES = 0.05             # metres, pixel size of the rendered heat map
MAP_PAD = 0.15             # metres, margin around the ESP32 rectangle so the ESP markers stay visible
GP_LENGTH_SCALE = 0.5      # metres, starting guess for how far signal patterns extend (GP learns the real value)
MAX_GAP = 0.6              # metres, blank out map areas further than this from any surveyed point

df = pd.read_csv(CSV_PATH)
#If this script already ran, drop previously inferred rows / flags so they don't compound
if 'interpolated' in df.columns:
    df = df[~df['interpolated'].astype(bool)].drop(columns='interpolated')
#Restore raw positions of readings corrected on a previous run, then drop old flags
if 'raw_x' in df.columns:
    fixed = df['raw_x'].notna()
    df.loc[fixed, 'x'] = df.loc[fixed, 'raw_x']
    df.loc[fixed, 'y'] = df.loc[fixed, 'raw_y']
df = df.drop(columns=['position_rejected', 'position_corrected', 'raw_x', 'raw_y', 'rssi_std'], errors='ignore')
df = df.sort_values('timestamp', kind='stable').reset_index(drop=True)
xy_all = df[['x', 'y']].to_numpy(dtype=float)
ts_all = df['timestamp'].to_numpy(dtype=float)


#--- Clean: speed-gate the track, then move rejected readings to a median position ---
#A reading passes if it is reachable from the last passing reading at MAX_SPEED (+ POS_NOISE).
#If the Pi really did end up somewhere else, REACQUIRE consistent readings in a row there re-start the track.
#Readings that fail keep their RSSI, but their position is replaced by the median x and y of the
#MEDIAN_NEIGHBOURS passing readings closest in time, so they are corrected rather than thrown away.
#(Using only passing readings stops a burst of bad positions from dragging the median out with it.)
def reachable(p, q, dt):
    return np.hypot(*(q - p)) <= MAX_SPEED * max(dt, 0.0) + POS_NOISE

accepted = np.zeros(len(df), bool)
last, pending = None, []
for i in range(len(df)):
    if last is not None and reachable(xy_all[last], xy_all[i], ts_all[i] - ts_all[last]):
        accepted[i], last, pending = True, i, []
        continue
    if pending and reachable(xy_all[pending[-1]], xy_all[i], ts_all[i] - ts_all[pending[-1]]):
        pending.append(i)
    else:
        pending = [i]
    if len(pending) >= REACQUIRE:
        accepted[pending] = True
        last, pending = pending[-1], []

corrected = ~accepted
acc_idx = np.flatnonzero(accepted)
xy_used = xy_all.copy()
for i in np.flatnonzero(corrected):
    nearest = acc_idx[np.argsort(np.abs(ts_all[acc_idx] - ts_all[i]), kind='stable')[:MEDIAN_NEIGHBOURS]]
    xy_used[i] = np.median(xy_all[nearest], axis=0)
print(f'Position filter: {accepted.sum()} of {len(df)} readings passed, '
      f'{corrected.sum()} moved to their local median position')

clean = df.copy()
clean[['x', 'y']] = np.round(xy_used, 2)
xy = clean[['x', 'y']].to_numpy(dtype=float)
rssi = clean[RSSI_COL].to_numpy(dtype=float)


#--- Fit a log-distance path-loss model: RSSI = P0 - 10*n*log10(d) ---
#Unknowns: effective source location (ax, ay), reference power P0 at 1 m, path-loss exponent n
def path_loss(params, pts):
    ax, ay, p0, n = params
    d = np.maximum(np.hypot(pts[:, 0] - ax, pts[:, 1] - ay), MIN_DIST)
    return p0 - 10 * n * np.log10(d)

start = np.r_[xy[np.argmax(rssi)], rssi.max(), 2.5]   # start at the strongest reading
lo_xy, hi_xy = xy.min(axis=0) - 1.0, xy.max(axis=0) + 1.0          # keep the source near the surveyed area
fit = least_squares(lambda p: path_loss(p, xy) - rssi, start, loss='soft_l1', f_scale=3.0,
                    bounds=([lo_xy[0], lo_xy[1], -90, 1.5], [hi_xy[0], hi_xy[1], -20, 6]))
ax, ay, p0, n_exp = fit.x
residuals = rssi - path_loss(fit.x, xy)
print(f'Path-loss fit: P0={p0:.1f} dBm, n={n_exp:.2f}, strongest-signal centre at ({ax:.2f}, {ay:.2f}), '
      f'MAE={np.mean(np.abs(residuals)):.2f} dB')


#--- ML model: Gaussian process regression on the path-loss residuals ---
#The path-loss curve is the baseline; the GP learns where the room deviates from it (walls, furniture,
#reflections). RBF = smooth spatial variation (no finer than POS_NOISE, since positions jitter that much),
#WhiteKernel = measurement noise, so repeated noisy readings
#at one spot are averaged rather than chased. Hyperparameters are learned by maximising the likelihood.
kernel = (ConstantKernel(4.0, (0.1, 100.0)) * RBF(GP_LENGTH_SCALE, (POS_NOISE, 5.0))
          + WhiteKernel(4.0, (0.1, 50.0)))
gpr = GaussianProcessRegressor(kernel=kernel, normalize_y=True, n_restarts_optimizer=3, random_state=0)
gpr.fit(xy, residuals)
print(f'GP kernel learned: {gpr.kernel_}')

def predict_rssi(pts):
    """Predicted RSSI (dBm) and its standard deviation at an (N, 2) array of x, y positions."""
    res_mean, res_std = gpr.predict(pts, return_std=True)
    return path_loss(fit.x, pts) + res_mean, res_std

pred_meas, _ = predict_rssi(xy)
print(f'GP model MAE on measured readings: {np.mean(np.abs(pred_meas - rssi)):.2f} dB')


#--- Infer RSSI between consecutive positions and write to CSV ---
#Points spaced STEP_SIZE apart along each step of the path (none for repeated positions) get the GP
#prediction plus its uncertainty (rssi_std, dBm).
new_pts, new_ts = [], []
for i in range(len(clean) - 1):
    if not reachable(xy[i], xy[i + 1], ts_all[i + 1] - ts_all[i]):
        continue                                   # never draw a path across an impossible jump
    seg_len = np.hypot(*(xy[i + 1] - xy[i]))
    n_new = int(seg_len // STEP_SIZE) - (seg_len % STEP_SIZE < 1e-9)   # points strictly inside the segment
    for k in range(1, n_new + 1):
        t = k / (n_new + 1)
        new_pts.append((1 - t) * xy[i] + t * xy[i + 1])
        new_ts.append(ts_all[i] + t * (ts_all[i + 1] - ts_all[i]))

new_rows = []
if new_pts:
    new_pts = np.array(new_pts)
    new_mean, new_std = predict_rssi(new_pts)
    new_rows = pd.DataFrame({'x': new_pts[:, 0].round(2), 'y': new_pts[:, 1].round(2),
                             RSSI_COL: new_mean.round(1), 'timestamp': np.round(new_ts, 3),
                             'interpolated': True, 'position_corrected': False,
                             'rssi_std': new_std.round(2)}).to_dict('records')

#Every reading is kept: x, y hold the position used for the map; raw_x, raw_y keep the original
#position of corrected readings (restored automatically on the next run).
orig = clean.assign(interpolated=False, position_corrected=corrected, rssi_std=np.nan,
                    raw_x=np.where(corrected, xy_all[:, 0], np.nan),
                    raw_y=np.where(corrected, xy_all[:, 1], np.nan))
out_cols = list(df.columns) + ['interpolated', 'position_corrected', 'raw_x', 'raw_y', 'rssi_std']
dense = (pd.concat([orig, pd.DataFrame(new_rows)], ignore_index=True)
           .sort_values('timestamp', kind='stable')[out_cols])
dense.to_csv(CSV_PATH, index=False)
print(f'Wrote {len(dense)} rows ({len(new_rows)} inferred, {corrected.sum()} position_corrected) to {CSV_PATH}')

gp = dense[['x', 'y']].to_numpy(float)          # surveyed positions (measured + inferred) for the map mask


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


#--- Heat map grid: GP prediction for every pixel inside the surveyed area ---
mx, my, GX, GY, mmask = surveyed_grid(MAP_RES)
pix = np.c_[GX[mmask], GY[mmask]]
vals, vals_std = predict_rssi(pix)
print(f'Heat map uncertainty: median {np.median(vals_std):.1f} dB, max {vals_std.max():.1f} dB')
GZ = np.full(GX.shape, np.nan)
GZ[mmask] = vals


#--- Determine permanent placement of WiFi access point ---
#Place the AP where the GP-predicted average RSSI is highest, i.e. the best-signal spot on the heat map.
#Only spots inside the room (the ESP32 rectangle) and within PLACE_RADIUS of an actual measured reading
#are considered, so the AP never lands in an extrapolated edge of the map. Each spot's prediction is
#lowered by UNCERTAINTY_WEIGHT x its uncertainty, so a strong but thinly measured spot doesn't win.
anc = np.array(list(ANCHORS.values()), dtype=float)
room_lo, room_hi = anc.min(axis=0), anc.max(axis=0)
in_room = np.all((pix >= room_lo) & (pix <= room_hi), axis=1)
near_meas = np.zeros(len(pix), bool)
for j in range(0, len(pix), 2000):
    c = pix[j:j + 2000]
    d2 = (c[:, None, 0] - xy[None, :, 0])**2 + (c[:, None, 1] - xy[None, :, 1])**2
    near_meas[j:j + 2000] = d2.min(axis=1) <= PLACE_RADIUS**2
allowed = in_room & near_meas
if not allowed.any():
    print('Warning: no measured readings inside the ESP32 rectangle; searching near all readings')
    allowed = near_meas
score = np.where(allowed, vals - UNCERTAINTY_WEIGHT * vals_std, -np.inf)
best = np.argmax(score)

x_position, y_position = pix[best]
z_position = ROOM_HEIGHT
print(f'Recommended AP placement: x={x_position:.2f}, y={y_position:.2f}, z={z_position:.2f} '
      f'(predicted {vals[best]:.1f} dBm +/- {vals_std[best]:.1f} dB; '
      f'{(~in_room).mean():.0%} of surveyed area lies outside the ESP32 rectangle)')


#--- Visual output: heat map of measured + inferred RSSI with AP placement ---
rssi_cmap = LinearSegmentedColormap.from_list('rssi', ['#c0392b', '#e67e22', '#f1c40f', '#a4c639', '#27ae60'])
rssi_cmap.set_bad('#f2f2f2')               # unsurveyed area

#Show only the room: blank out map pixels outside the ESP32 rectangle
GZ[(GX < room_lo[0]) | (GX > room_hi[0]) | (GY < room_lo[1]) | (GY > room_hi[1])] = np.nan

fig, axp = plt.subplots(figsize=(8, 7.5))
axp.set_facecolor('#f2f2f2')               # unsurveyed parts of the room show grey
im = axp.imshow(np.ma.masked_invalid(GZ), origin='lower', cmap=rssi_cmap, vmin=RSSI_RED, vmax=RSSI_GREEN,
                extent=(mx[0], mx[-1], my[0], my[-1]), interpolation='bilinear')
cbar = fig.colorbar(im, ax=axp, shrink=0.85, extend='both')
cbar.set_label(f'{RSSI_COL} (dBm)')

axp.scatter(xy[:, 0], xy[:, 1], s=8, c='#222222', alpha=0.5, linewidths=0, label='Measured positions')
axp.add_patch(plt.Rectangle(room_lo, *(room_hi - room_lo), fill=False, ls='--', lw=1,
                            ec='#555555', label='Room (ESP32 rectangle)'))
axp.scatter(anc[:, 0], anc[:, 1], marker='^', s=110, c='#6a3d9a', edgecolors='white', linewidths=1,
            zorder=5, label='ESP32')
for name, (ex, ey) in ANCHORS.items():
    right = ex > (room_lo[0] + room_hi[0]) / 2          # keep labels inside the room outline
    top = ey > (room_lo[1] + room_hi[1]) / 2
    axp.annotate(name, (ex, ey), xytext=(-6 if right else 6, -12 if top else 6), textcoords='offset points',
                 ha='right' if right else 'left', fontsize=8, color='#6a3d9a')
axp.scatter([x_position], [y_position], marker='*', s=420, c='#1f4e9c', edgecolors='white',
            linewidths=1.5, zorder=5, label='Recommended AP placement')
axp.annotate(f'AP ({x_position:.2f}, {y_position:.2f}, {z_position:.2f} m)', (x_position, y_position),
             xytext=(10, 10), textcoords='offset points', fontsize=9, color='#1f4e9c', weight='bold')

axp.set_title('WiFi signal strength heat map')
axp.set_xlabel('x (m)')
axp.set_ylabel('y (m)')
axp.set_xlim(room_lo[0] - MAP_PAD, room_hi[0] + MAP_PAD)   # limit the map to the ESP32 placements
axp.set_ylim(room_lo[1] - MAP_PAD, room_hi[1] + MAP_PAD)
axp.set_aspect('equal')
axp.legend(loc='upper center', bbox_to_anchor=(0.5, -0.09), ncol=4, fontsize=8, frameon=False)
fig.tight_layout()
fig.savefig(HEATMAP_PATH, dpi=150)
print(f'Saved heat map to {HEATMAP_PATH}')
if matplotlib.get_backend().lower() != 'agg':
    plt.show()
