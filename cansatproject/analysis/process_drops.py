#!/usr/bin/env python3
"""
AeroTrackNow Drop Test Data Processor
=======================================
Processes CSV files from drop test firmware and outputs calibrated
flight parameters ready to paste into the flight code.

Usage:
    python process_drops.py <csv_file_or_directory>

Examples:
    python process_drops.py drop_T0_12345.csv           # Process one file
    python process_drops.py ../sd_card/                  # Process all CSVs in directory
    python process_drops.py drop1.csv drop2.csv drop3.csv  # Multiple files

Output:
    - Prints calibrated constants to terminal
    - Saves plots to analysis/plots/ directory
    - Saves summary CSV to analysis/results/

Install dependencies:
    pip install pandas matplotlib numpy
"""

import sys
import os
import glob
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from pathlib import Path

# ===================== CONFIGURATION =====================
# Parafoil deployment transient — skip this many seconds after drop
DEPLOYMENT_SKIP_S = 8.0

# Steady-state window — skip first N seconds of each phase for transient
PHASE_TRANSIENT_SKIP_S = 5.0

# Landing detection threshold
LANDING_SINK_THRESHOLD = 0.5  # m/s

# Minimum data points needed per phase for valid measurement
MIN_POINTS_PER_PHASE = 50  # 2.5 seconds at 20 Hz

# Expected ranges for sanity checking
EXPECTED_SINK_RANGE = (2.0, 12.0)       # m/s
EXPECTED_GLIDE_RANGE = (0.5, 5.0)       # ratio
EXPECTED_TURN_RATE_RANGE = (0.0, 2.0)   # rad/s
EXPECTED_HEADING_OFFSET_RANGE = (-3.14, 3.14)  # rad

# Plot output directory
PLOT_DIR = Path("plots")
RESULT_DIR = Path("results")


def load_csv(filepath):
    """Load a drop test CSV file into a pandas DataFrame."""
    print(f"Loading: {filepath}")
    df = pd.read_csv(filepath)
    print(f"  Loaded {len(df)} rows, columns: {list(df.columns)}")

    # Basic validation
    required_cols = ['time_ms', 'baro_alt_m', 'sink_rate_raw', 'sink_rate_filtered',
                     'test_phase', 'servo_cmd_L', 'servo_cmd_R', 'accel_mag']
    missing = [c for c in required_cols if c not in df.columns]
    if missing:
        print(f"  WARNING: Missing columns: {missing}")
        return None

    # Add derived columns
    df['time_s'] = (df['time_ms'] - df['time_ms'].iloc[0]) / 1000.0
    df['brake_symmetric'] = (df['servo_cmd_L'] + df['servo_cmd_R']) / 2.0
    df['brake_differential'] = df['servo_cmd_R'] - df['servo_cmd_L']

    return df


def find_drop_time(df):
    """Find the moment of drop from accelerometer data."""
    # Look for near-zero-g period (free fall)
    freefall_mask = df['accel_mag'] < 3.0
    if freefall_mask.sum() < 3:
        # Try looking for accel spike instead
        spike_mask = df['accel_mag'] > 15.0
        if spike_mask.sum() > 0:
            idx = spike_mask.idxmax()
            drop_time = df.loc[idx, 'time_s']
            print(f"  Drop detected (accel spike) at t={drop_time:.1f}s")
            return drop_time

        # Fallback: use the first time test_phase goes from -1 to 0+
        phase_change = df[df['test_phase'] >= 0]
        if len(phase_change) > 0:
            drop_time = phase_change['time_s'].iloc[0] - 5.0  # subtract deploy delay
            print(f"  Drop detected (phase change) at t={drop_time:.1f}s")
            return max(0, drop_time)

        print("  WARNING: Could not detect drop time, using t=0")
        return 0.0

    # Find first sustained free-fall period
    consecutive = 0
    for idx in df.index:
        if df.loc[idx, 'accel_mag'] < 3.0:
            consecutive += 1
            if consecutive >= 3:
                drop_time = df.loc[idx - 2, 'time_s']
                print(f"  Drop detected (free-fall) at t={drop_time:.1f}s")
                return drop_time
        else:
            consecutive = 0

    print("  WARNING: Could not detect drop time, using t=0")
    return 0.0


def find_landing_time(df, drop_time):
    """Find landing time from sink rate going near zero."""
    post_drop = df[df['time_s'] > drop_time + 30]  # at least 30s after drop
    if len(post_drop) == 0:
        return df['time_s'].iloc[-1]

    # Look for sustained near-zero sink rate
    consecutive = 0
    for idx in post_drop.index:
        if abs(post_drop.loc[idx, 'sink_rate_filtered']) < LANDING_SINK_THRESHOLD:
            consecutive += 1
            if consecutive >= 40:  # 2 seconds at 20 Hz
                landing_time = post_drop.loc[idx - 39, 'time_s']
                print(f"  Landing detected at t={landing_time:.1f}s")
                return landing_time
        else:
            consecutive = 0

    return df['time_s'].iloc[-1]


def extract_steady_state(df, drop_time, landing_time):
    """Extract the steady-state descent data (between deployment and landing)."""
    start = drop_time + DEPLOYMENT_SKIP_S
    end = landing_time - 2.0  # stop 2s before landing
    mask = (df['time_s'] >= start) & (df['time_s'] <= end)
    steady = df[mask].copy()
    print(f"  Steady-state window: {start:.1f}s to {end:.1f}s ({len(steady)} rows)")
    return steady


def compute_sink_rate_by_phase(steady_df):
    """Compute median sink rate for each test phase."""
    results = {}
    for phase in sorted(steady_df['test_phase'].unique()):
        if phase < 0:
            continue
        phase_data = steady_df[steady_df['test_phase'] == phase]
        # Skip phase transient
        if len(phase_data) > 0:
            phase_start = phase_data['time_s'].iloc[0]
            stable = phase_data[phase_data['time_s'] >= phase_start + PHASE_TRANSIENT_SKIP_S]
            if len(stable) >= MIN_POINTS_PER_PHASE:
                brake = stable['brake_symmetric'].median()
                sink = stable['sink_rate_filtered'].median()
                sink_std = stable['sink_rate_filtered'].std()
                results[phase] = {
                    'brake': brake,
                    'sink_rate': sink,
                    'sink_rate_std': sink_std,
                    'n_points': len(stable)
                }
                print(f"  Phase {phase}: brake={brake:.2f}, sink={sink:.2f}±{sink_std:.2f} m/s ({len(stable)} pts)")
            else:
                print(f"  Phase {phase}: SKIPPED — only {len(stable)} points (need {MIN_POINTS_PER_PHASE})")
    return results


def compute_glide_ratio_by_phase(steady_df):
    """Compute glide ratio for each test phase from GNSS ground speed and sink rate."""
    results = {}
    for phase in sorted(steady_df['test_phase'].unique()):
        if phase < 0:
            continue
        phase_data = steady_df[steady_df['test_phase'] == phase]
        if len(phase_data) > 0:
            phase_start = phase_data['time_s'].iloc[0]
            stable = phase_data[phase_data['time_s'] >= phase_start + PHASE_TRANSIENT_SKIP_S]
            if len(stable) >= MIN_POINTS_PER_PHASE:
                brake = stable['brake_symmetric'].median()
                speed = stable['gnss_speed_mps'].median()
                sink = stable['sink_rate_filtered'].median()
                if sink > 0.5:  # avoid division by near-zero
                    glide = speed / sink
                    results[phase] = {
                        'brake': brake,
                        'glide_ratio': glide,
                        'ground_speed': speed,
                        'sink_rate': sink,
                        'n_points': len(stable)
                    }
                    print(f"  Phase {phase}: brake={brake:.2f}, glide={glide:.2f} (speed={speed:.1f}, sink={sink:.1f})")

                    # Also compute from total horizontal/vertical displacement
                    if 'gnss_lat' in stable.columns and 'gnss_lon' in stable.columns:
                        lat1, lon1 = stable['gnss_lat'].iloc[0], stable['gnss_lon'].iloc[0]
                        lat2, lon2 = stable['gnss_lat'].iloc[-1], stable['gnss_lon'].iloc[-1]
                        horiz = haversine_m(lat1, lon1, lat2, lon2)
                        vert = stable['baro_alt_m'].iloc[0] - stable['baro_alt_m'].iloc[-1]
                        if vert > 10:
                            glide_total = horiz / vert
                            results[phase]['glide_ratio_total'] = glide_total
                            print(f"          (total displacement glide = {glide_total:.2f})")
    return results


def compute_turn_rate_by_phase(steady_df):
    """Compute turn rate for each test phase from heading change over time."""
    results = {}
    for phase in sorted(steady_df['test_phase'].unique()):
        if phase < 0:
            continue
        phase_data = steady_df[steady_df['test_phase'] == phase]
        if len(phase_data) > 0:
            phase_start = phase_data['time_s'].iloc[0]
            stable = phase_data[phase_data['time_s'] >= phase_start + PHASE_TRANSIENT_SKIP_S]
            if len(stable) >= MIN_POINTS_PER_PHASE:
                # Compute heading rate from heading differences
                heading = stable['heading_rad'].values
                time_s = stable['time_s'].values

                # Unwrap heading for continuous angle
                heading_unwrapped = np.unwrap(heading)

                # Compute total heading change and time
                total_heading_change = heading_unwrapped[-1] - heading_unwrapped[0]
                total_time = time_s[-1] - time_s[0]

                if total_time > 1.0:
                    turn_rate = total_heading_change / total_time  # rad/s

                    # Get differential brake
                    diff_brake = stable['brake_differential'].median()
                    cmd_L = stable['servo_cmd_L'].median()
                    cmd_R = stable['servo_cmd_R'].median()

                    results[phase] = {
                        'turn_rate_rad_s': turn_rate,
                        'total_heading_deg': np.degrees(total_heading_change),
                        'duration_s': total_time,
                        'cmd_L': cmd_L,
                        'cmd_R': cmd_R,
                        'diff_brake': diff_brake,
                        'n_points': len(stable)
                    }
                    print(f"  Phase {phase}: turn_rate={turn_rate:.3f} rad/s "
                          f"({np.degrees(turn_rate):.1f}°/s), "
                          f"L={cmd_L:.2f} R={cmd_R:.2f}")
    return results


def compute_heading_offset(steady_df):
    """Compare IMU heading to GNSS ground track during straight flight.
    Only valid when ground speed > 2 m/s and brake is symmetric (not turning)."""
    mask = (steady_df['gnss_speed_mps'] > 2.0) & \
           (abs(steady_df['brake_differential']) < 0.05)
    straight = steady_df[mask]

    if len(straight) < 50:
        print("  WARNING: Not enough straight-flight data for heading offset")
        return None

    gnss_track_rad = np.radians(straight['gnss_track_deg'].values)
    imu_heading = straight['heading_rad'].values

    # Compute angular difference, wrap to [-pi, pi]
    delta = gnss_track_rad - imu_heading
    delta = (delta + np.pi) % (2 * np.pi) - np.pi

    offset_median = np.median(delta)
    offset_std = np.std(delta)

    print(f"  Heading offset: {offset_median:.4f} rad ({np.degrees(offset_median):.1f}°)")
    print(f"  Heading offset std: {offset_std:.4f} rad ({np.degrees(offset_std):.1f}°)")

    return {'offset_rad': offset_median, 'offset_std': offset_std, 'n_points': len(straight)}


def extract_drop_signature(df, drop_time):
    """Extract accelerometer data around the drop for characterizing drop detection."""
    window_before = 2.0
    window_after = 10.0
    mask = (df['time_s'] >= drop_time - window_before) & \
           (df['time_s'] <= drop_time + window_after)
    drop_data = df[mask]

    if len(drop_data) == 0:
        return None

    # Find the minimum accel (free-fall) and maximum accel (deployment jolt)
    min_accel = drop_data['accel_mag'].min()
    max_accel = drop_data['accel_mag'].max()
    pre_drop = df[df['time_s'] < drop_time]['accel_mag']
    baseline_accel = pre_drop.tail(20).median() if len(pre_drop) >= 20 else 9.81

    print(f"  Drop signature: baseline={baseline_accel:.1f}, min={min_accel:.1f}, max={max_accel:.1f} m/s²")

    return {
        'baseline_accel': baseline_accel,
        'freefall_min_accel': min_accel,
        'deployment_max_accel': max_accel,
        'data': drop_data
    }


def extract_landing_signature(df, landing_time):
    """Extract data around landing for characterizing landing detection."""
    window_before = 10.0
    window_after = 5.0
    mask = (df['time_s'] >= landing_time - window_before) & \
           (df['time_s'] <= landing_time + window_after)
    landing_data = df[mask]

    if len(landing_data) == 0:
        return None

    # Sink rate at various points before landing
    pre_land = landing_data[landing_data['time_s'] < landing_time]
    if len(pre_land) >= 20:
        sink_5s = pre_land[pre_land['time_s'] >= landing_time - 5.0]['sink_rate_filtered'].median()
        sink_2s = pre_land[pre_land['time_s'] >= landing_time - 2.0]['sink_rate_filtered'].median()
        print(f"  Landing: sink at -5s={sink_5s:.2f}, at -2s={sink_2s:.2f} m/s")
        return {
            'sink_5s_before': sink_5s,
            'sink_2s_before': sink_2s,
            'data': landing_data
        }
    return None


def haversine_m(lat1, lon1, lat2, lon2):
    """Haversine distance in meters between two lat/lon points (degrees)."""
    R = 6371000
    dlat = np.radians(lat2 - lat1)
    dlon = np.radians(lon2 - lon1)
    a = np.sin(dlat/2)**2 + np.cos(np.radians(lat1)) * np.cos(np.radians(lat2)) * np.sin(dlon/2)**2
    return R * 2 * np.arctan2(np.sqrt(a), np.sqrt(1-a))


# ===================== PLOTTING =====================

def plot_overview(df, drop_time, landing_time, filepath):
    """Plot altitude, sink rate, accel, and servos over the full flight."""
    fig, axes = plt.subplots(4, 1, figsize=(14, 12), sharex=True)
    t = df['time_s']

    # Altitude
    axes[0].plot(t, df['baro_alt_m'], label='Baro alt', linewidth=0.8)
    if 'gnss_alt_m' in df.columns:
        axes[0].plot(t, df['gnss_alt_m'], label='GNSS alt', linewidth=0.8, alpha=0.7)
    axes[0].axvline(drop_time, color='red', linestyle='--', label='Drop')
    axes[0].axvline(landing_time, color='green', linestyle='--', label='Landing')
    axes[0].set_ylabel('Altitude (m)')
    axes[0].legend(fontsize=8)
    axes[0].grid(True, alpha=0.3)

    # Sink rate
    axes[1].plot(t, df['sink_rate_filtered'], label='Filtered', linewidth=0.8)
    axes[1].plot(t, df['sink_rate_raw'], label='Raw', linewidth=0.5, alpha=0.5)
    axes[1].axvline(drop_time, color='red', linestyle='--')
    axes[1].axvline(landing_time, color='green', linestyle='--')
    axes[1].set_ylabel('Sink rate (m/s)')
    axes[1].legend(fontsize=8)
    axes[1].grid(True, alpha=0.3)

    # Accelerometer
    axes[2].plot(t, df['accel_mag'], linewidth=0.8)
    axes[2].axvline(drop_time, color='red', linestyle='--')
    axes[2].axhline(3.0, color='orange', linestyle=':', label='Freefall threshold')
    axes[2].set_ylabel('Accel (m/s²)')
    axes[2].legend(fontsize=8)
    axes[2].grid(True, alpha=0.3)

    # Servos
    axes[3].plot(t, df['servo_cmd_L'], label='Left', linewidth=0.8)
    axes[3].plot(t, df['servo_cmd_R'], label='Right', linewidth=0.8)
    # Color background by test phase
    phases = df['test_phase'].unique()
    colors = plt.cm.Set3(np.linspace(0, 1, max(len(phases), 1)))
    for i, phase in enumerate(sorted(phases)):
        if phase < 0:
            continue
        phase_mask = df['test_phase'] == phase
        if phase_mask.sum() > 0:
            phase_times = df.loc[phase_mask, 'time_s']
            axes[3].axvspan(phase_times.iloc[0], phase_times.iloc[-1],
                          alpha=0.15, color=colors[i % len(colors)])
    axes[3].set_ylabel('Servo cmd')
    axes[3].set_xlabel('Time (s)')
    axes[3].legend(fontsize=8)
    axes[3].grid(True, alpha=0.3)

    plt.suptitle(f'Drop Test Overview — {Path(filepath).stem}', fontsize=14)
    plt.tight_layout()
    outpath = PLOT_DIR / f'{Path(filepath).stem}_overview.png'
    plt.savefig(outpath, dpi=150)
    print(f"  Saved plot: {outpath}")
    plt.close()


def plot_brake_response(sink_results, glide_results, filepath):
    """Plot sink rate and glide ratio vs brake percentage."""
    if not sink_results and not glide_results:
        return

    fig, axes = plt.subplots(1, 2, figsize=(12, 5))

    # Sink rate vs brake
    if sink_results:
        brakes = [r['brake'] for r in sink_results.values()]
        sinks = [r['sink_rate'] for r in sink_results.values()]
        stds = [r['sink_rate_std'] for r in sink_results.values()]
        axes[0].errorbar(brakes, sinks, yerr=stds, fmt='o-', capsize=5, linewidth=2, markersize=8)
        axes[0].set_xlabel('Brake Position (normalized)')
        axes[0].set_ylabel('Sink Rate (m/s)')
        axes[0].set_title('Sink Rate vs Brake')
        axes[0].grid(True, alpha=0.3)

    # Glide ratio vs brake
    if glide_results:
        brakes = [r['brake'] for r in glide_results.values()]
        glides = [r['glide_ratio'] for r in glide_results.values()]
        axes[1].plot(brakes, glides, 'o-', linewidth=2, markersize=8)
        axes[1].set_xlabel('Brake Position (normalized)')
        axes[1].set_ylabel('Glide Ratio')
        axes[1].set_title('Glide Ratio vs Brake')
        axes[1].grid(True, alpha=0.3)

    plt.suptitle(f'Brake Response — {Path(filepath).stem}', fontsize=14)
    plt.tight_layout()
    outpath = PLOT_DIR / f'{Path(filepath).stem}_brake_response.png'
    plt.savefig(outpath, dpi=150)
    print(f"  Saved plot: {outpath}")
    plt.close()


def plot_heading_comparison(steady_df, filepath):
    """Plot IMU heading vs GNSS ground track."""
    mask = steady_df['gnss_speed_mps'] > 1.0
    data = steady_df[mask]
    if len(data) < 10:
        return

    fig, axes = plt.subplots(2, 1, figsize=(14, 8), sharex=True)

    t = data['time_s']
    imu_deg = np.degrees(data['heading_rad'])
    gnss_deg = data['gnss_track_deg']

    axes[0].plot(t, imu_deg, label='IMU heading', linewidth=0.8)
    axes[0].plot(t, gnss_deg, label='GNSS track', linewidth=0.8)
    axes[0].set_ylabel('Heading (°)')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    delta = gnss_deg - imu_deg
    delta = ((delta + 180) % 360) - 180  # wrap to [-180, 180]
    axes[1].plot(t, delta, linewidth=0.8)
    axes[1].axhline(np.median(delta), color='red', linestyle='--',
                   label=f'Median offset: {np.median(delta):.1f}°')
    axes[1].set_ylabel('GNSS - IMU (°)')
    axes[1].set_xlabel('Time (s)')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    plt.suptitle(f'Heading Comparison — {Path(filepath).stem}', fontsize=14)
    plt.tight_layout()
    outpath = PLOT_DIR / f'{Path(filepath).stem}_heading.png'
    plt.savefig(outpath, dpi=150)
    print(f"  Saved plot: {outpath}")
    plt.close()


def plot_drop_signature(drop_sig, filepath):
    """Plot accelerometer data around the drop event."""
    if drop_sig is None:
        return

    data = drop_sig['data']
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.plot(data['time_s'], data['accel_mag'], linewidth=0.8)
    ax.axhline(3.0, color='orange', linestyle=':', label='Freefall threshold (3.0)')
    ax.axhline(9.81, color='gray', linestyle=':', alpha=0.5, label='1g reference')
    ax.set_xlabel('Time (s)')
    ax.set_ylabel('Accel magnitude (m/s²)')
    ax.set_title(f'Drop Detection Signature — {Path(filepath).stem}')
    ax.legend()
    ax.grid(True, alpha=0.3)
    plt.tight_layout()
    outpath = PLOT_DIR / f'{Path(filepath).stem}_drop_signature.png'
    plt.savefig(outpath, dpi=150)
    print(f"  Saved plot: {outpath}")
    plt.close()


# ===================== MAIN PROCESSING =====================

def process_file(filepath):
    """Process a single drop test CSV file."""
    print(f"\n{'='*60}")
    print(f"Processing: {filepath}")
    print(f"{'='*60}")

    df = load_csv(filepath)
    if df is None:
        return None

    # Detect events
    drop_time = find_drop_time(df)
    landing_time = find_landing_time(df, drop_time)

    # Extract steady-state data
    steady = extract_steady_state(df, drop_time, landing_time)
    if len(steady) == 0:
        print("  ERROR: No steady-state data found!")
        return None

    # Determine test type from servo commands
    has_differential = (abs(steady['brake_differential']) > 0.05).sum() > 100
    has_symmetric = (abs(steady['brake_differential']) < 0.05).sum() > 100

    results = {
        'filepath': filepath,
        'drop_time': drop_time,
        'landing_time': landing_time,
        'descent_time': landing_time - drop_time,
    }

    # Compute metrics
    print("\n--- Sink Rate by Phase ---")
    results['sink'] = compute_sink_rate_by_phase(steady)

    print("\n--- Glide Ratio by Phase ---")
    results['glide'] = compute_glide_ratio_by_phase(steady)

    if has_differential:
        print("\n--- Turn Rate by Phase ---")
        results['turn'] = compute_turn_rate_by_phase(steady)
    else:
        results['turn'] = {}

    if has_symmetric:
        print("\n--- Heading Offset ---")
        results['heading'] = compute_heading_offset(steady)
    else:
        results['heading'] = None

    print("\n--- Drop Signature ---")
    results['drop_sig'] = extract_drop_signature(df, drop_time)

    print("\n--- Landing Signature ---")
    results['landing_sig'] = extract_landing_signature(df, landing_time)

    # Generate plots
    print("\n--- Generating Plots ---")
    plot_overview(df, drop_time, landing_time, filepath)
    plot_brake_response(results['sink'], results['glide'], filepath)
    plot_heading_comparison(steady, filepath)
    plot_drop_signature(results['drop_sig'], filepath)

    return results


def aggregate_results(all_results):
    """Combine results from multiple drops into final calibrated values."""
    print(f"\n{'='*60}")
    print("AGGREGATED RESULTS")
    print(f"{'='*60}")

    # Collect all brake/sink/glide data points
    brake_sink = {}  # brake_level -> list of sink_rate measurements
    brake_glide = {}
    turn_rates = {}
    heading_offsets = []

    for result in all_results:
        if result is None:
            continue

        for phase, data in result.get('sink', {}).items():
            brake = round(data['brake'] * 4) / 4  # Round to nearest 0.25
            if brake not in brake_sink:
                brake_sink[brake] = []
            brake_sink[brake].append(data['sink_rate'])

        for phase, data in result.get('glide', {}).items():
            brake = round(data['brake'] * 4) / 4
            if brake not in brake_glide:
                brake_glide[brake] = []
            brake_glide[brake].append(data['glide_ratio'])

        for phase, data in result.get('turn', {}).items():
            key = f"L{data['cmd_L']:.2f}_R{data['cmd_R']:.2f}"
            if key not in turn_rates:
                turn_rates[key] = []
            turn_rates[key].append(data)

        if result.get('heading') is not None:
            heading_offsets.append(result['heading']['offset_rad'])

    # Build calibrated tables
    print("\n--- Calibrated Brake Response Tables ---")
    brake_levels = [0.0, 0.25, 0.50, 0.75, 1.0]

    sink_table = []
    glide_table = []

    for bl in brake_levels:
        if bl in brake_sink:
            sink = np.median(brake_sink[bl])
            sink_table.append(sink)
            print(f"  Brake {bl:.2f}: sink = {sink:.2f} m/s "
                  f"(from {len(brake_sink[bl])} measurements)")
        else:
            sink_table.append(None)
            print(f"  Brake {bl:.2f}: NO DATA")

        if bl in brake_glide:
            glide = np.median(brake_glide[bl])
            glide_table.append(glide)
            print(f"  Brake {bl:.2f}: glide = {glide:.2f}")
        else:
            glide_table.append(None)

    # Compute turn rate scale table
    print("\n--- Turn Rate Analysis ---")
    # Step 1: For each measurement, compute turn rate per unit differential
    # at each symmetric brake level
    brake_turn_rates = {}  # rounded symmetric brake -> list of |turn_rate| / |differential|
    for key, data_list in turn_rates.items():
        for d in data_list:
            sym_brake = (d['cmd_L'] + d['cmd_R']) / 2.0
            diff_mag = abs(d['cmd_R'] - d['cmd_L'])
            if diff_mag < 0.05:
                continue  # Skip neutral/recovery phases
            rate_per_diff = abs(d['turn_rate_rad_s']) / diff_mag
            brake_rounded = round(sym_brake * 4) / 4  # Snap to 0.25 grid
            if brake_rounded not in brake_turn_rates:
                brake_turn_rates[brake_rounded] = []
            brake_turn_rates[brake_rounded].append(rate_per_diff)
            print(f"  L={d['cmd_L']:.2f} R={d['cmd_R']:.2f}: "
                  f"|rate|={abs(d['turn_rate_rad_s']):.3f} rad/s, "
                  f"diff={diff_mag:.2f}, "
                  f"rate/diff={rate_per_diff:.3f} rad/s/unit "
                  f"(sym brake={sym_brake:.2f})")

    # Step 2: Average at each measured brake level
    measured_scale = {}
    for brake, rates in sorted(brake_turn_rates.items()):
        median_rate = np.median(rates)
        measured_scale[brake] = median_rate
        print(f"  Brake {brake:.2f}: median turn rate/diff = {median_rate:.3f} rad/s/unit "
              f"({np.degrees(median_rate):.1f}°/s/unit, n={len(rates)})")

    # Step 3: Fit linear model and build 5-point table
    turn_scale_table = None
    if len(measured_scale) >= 2:
        # Fit linear: rate_per_diff = a + b * brake
        brakes_m = np.array(list(measured_scale.keys()))
        rates_m = np.array(list(measured_scale.values()))
        coeffs = np.polyfit(brakes_m, rates_m, 1)  # [slope, intercept]
        rate_at_zero = coeffs[1]  # Extrapolated turn rate/diff at brake=0
        if rate_at_zero <= 0.01:
            # Linear model extrapolation unreliable — use ratio between measured levels instead
            print("  WARNING: Extrapolated rate at brake=0 is non-positive; using flat scale")
            turn_scale_table = [1.0] * len(brake_levels)
        else:
            # Build scale table normalized to brake=0
            turn_scale_table = []
            for bl in brake_levels:
                predicted_rate = coeffs[1] + coeffs[0] * bl
                if predicted_rate <= 0:
                    print(f"  WARNING: Predicted rate at brake {bl:.2f} is negative; clamping scale to 0.5")
                scale = predicted_rate / rate_at_zero
                scale = max(0.5, min(2.0, scale))  # Clamp to reasonable range
                turn_scale_table.append(scale)
                marker = "(measured)" if bl in measured_scale else "(extrapolated)"
                print(f"  Scale at brake {bl:.2f}: {scale:.2f} {marker}")
    elif len(measured_scale) == 1:
        # Only one brake level measured — assume flat scale
        print("  WARNING: Only one brake level measured; assuming flat turn rate scale")
        turn_scale_table = [1.0] * len(brake_levels)
    else:
        print("  No turn rate data available")

    # Heading offset
    print("\n--- Heading Calibration ---")
    if heading_offsets:
        offset = np.median(heading_offsets)
        offset_std = np.std(heading_offsets)
        print(f"  Heading offset: {offset:.4f} rad ({np.degrees(offset):.1f}°)")
        print(f"  Standard deviation: {offset_std:.4f} rad ({np.degrees(offset_std):.1f}°)")
    else:
        offset = None
        print("  No heading offset data available")

    # Drop detection
    print("\n--- Drop Detection ---")
    for result in all_results:
        if result and result.get('drop_sig'):
            sig = result['drop_sig']
            print(f"  {result['filepath']}:")
            print(f"    Baseline accel: {sig['baseline_accel']:.1f} m/s²")
            print(f"    Free-fall min:  {sig['freefall_min_accel']:.1f} m/s²")
            print(f"    Deploy max:     {sig['deployment_max_accel']:.1f} m/s²")

    # ===================== OUTPUT CODE =====================
    print(f"\n{'='*60}")
    print("COPY-PASTE INTO FLIGHT CODE")
    print(f"{'='*60}")

    # Sink rate table
    print("\n// ===== Calibrated from drop tests =====")
    if all(s is not None for s in sink_table):
        vals = ", ".join(f"{s:.1f}f" for s in sink_table)
        print(f"static constexpr float SINK_RATE_TABLE[] = {{{vals}}};")
        print(f"static constexpr float NOMINAL_SINK_RATE = {sink_table[0]:.1f}f;")
    else:
        print("// INCOMPLETE: Missing sink rate data for some brake levels")
        for i, bl in enumerate(brake_levels):
            val = f"{sink_table[i]:.1f}" if sink_table[i] else "???"
            print(f"//   brake={bl:.2f}: sink={val}")

    # Glide ratio table
    if all(g is not None for g in glide_table):
        vals = ", ".join(f"{g:.2f}f" for g in glide_table)
        print(f"static constexpr float GLIDE_RATIO_TABLE[] = {{{vals}}};")
        print(f"static constexpr float PARAFOIL_GLIDE_RATIO = {glide_table[0]:.2f}f;")
    else:
        print("// INCOMPLETE: Missing glide ratio data for some brake levels")

    # Turn rate scale table
    if turn_scale_table is not None:
        vals = ", ".join(f"{s:.2f}f" for s in turn_scale_table)
        print(f"static constexpr float TURN_RATE_SCALE_TABLE[] = {{{vals}}};")
    else:
        print("// TURN_RATE_SCALE_TABLE: No turn rate data (run drop test type 3)")

    # Heading offset
    if offset is not None:
        print(f"static constexpr float HEADING_OFFSET_RAD = {offset:.4f}f;")
    else:
        print("// HEADING_OFFSET_RAD: No data collected")

    # Stability detection (from 0% brake sink rate)
    if sink_table[0] is not None:
        nominal = sink_table[0]
        print(f"static constexpr float STABLE_SINK_MIN = {max(nominal - 1.0, 2.0):.1f}f;")
        print(f"static constexpr float STABLE_SINK_MAX = {nominal + 1.0:.1f}f;")

    # Sanity checks
    print(f"\n{'='*60}")
    print("SANITY CHECKS")
    print(f"{'='*60}")

    all_ok = True
    if sink_table[0] is not None:
        if not (EXPECTED_SINK_RANGE[0] <= sink_table[0] <= EXPECTED_SINK_RANGE[1]):
            print(f"  WARNING: Nominal sink rate {sink_table[0]:.1f} outside expected {EXPECTED_SINK_RANGE}")
            all_ok = False

    if glide_table[0] is not None:
        if not (EXPECTED_GLIDE_RANGE[0] <= glide_table[0] <= EXPECTED_GLIDE_RANGE[1]):
            print(f"  WARNING: Glide ratio {glide_table[0]:.2f} outside expected {EXPECTED_GLIDE_RANGE}")
            all_ok = False

    # Check monotonicity
    valid_sinks = [s for s in sink_table if s is not None]
    if len(valid_sinks) >= 3:
        if not all(valid_sinks[i] <= valid_sinks[i+1] + 0.1 for i in range(len(valid_sinks)-1)):
            print("  WARNING: Sink rate is NOT monotonically increasing with brake!")
            all_ok = False

    valid_glides = [g for g in glide_table if g is not None]
    if len(valid_glides) >= 3:
        if not all(valid_glides[i] >= valid_glides[i+1] - 0.1 for i in range(len(valid_glides)-1)):
            print("  WARNING: Glide ratio is NOT monotonically decreasing with brake!")
            all_ok = False

    if all_ok:
        print("  All sanity checks PASSED")

    return {
        'sink_table': sink_table,
        'glide_table': glide_table,
        'turn_scale_table': turn_scale_table,
        'heading_offset': offset,
        'turn_rates': turn_rates,
    }


def main():
    if len(sys.argv) < 2:
        print("Usage: python process_drops.py <csv_file_or_directory> [more_files...]")
        print("")
        print("Examples:")
        print("  python process_drops.py drop_T0_12345.csv")
        print("  python process_drops.py /path/to/sd_card/")
        print("  python process_drops.py drop1.csv drop2.csv drop3.csv")
        sys.exit(1)

    # Create output directories
    PLOT_DIR.mkdir(exist_ok=True)
    RESULT_DIR.mkdir(exist_ok=True)

    # Collect all CSV files
    csv_files = []
    for arg in sys.argv[1:]:
        if os.path.isdir(arg):
            csv_files.extend(sorted(glob.glob(os.path.join(arg, "*.csv"))))
        elif os.path.isfile(arg):
            csv_files.append(arg)
        else:
            print(f"WARNING: {arg} not found, skipping")

    if not csv_files:
        print("ERROR: No CSV files found!")
        sys.exit(1)

    print(f"Found {len(csv_files)} CSV file(s) to process:")
    for f in csv_files:
        print(f"  - {f}")

    # Process each file
    all_results = []
    for filepath in csv_files:
        result = process_file(filepath)
        all_results.append(result)

    # Aggregate results
    valid_results = [r for r in all_results if r is not None]
    if valid_results:
        aggregate_results(valid_results)
    else:
        print("\nERROR: No valid results to aggregate!")

    print(f"\nDone! Plots saved to: {PLOT_DIR.absolute()}")


if __name__ == "__main__":
    main()
