import os
import glob
import csv

data_dir = '../sensordata'
files = glob.glob(os.path.join(data_dir, '*.csv'))

def subsample_to_1s(rows):
    """Simuleer 1s WDT interval (productie-snelheid)."""
    if not rows: return []
    subsampled = [rows[0]]
    last_ts = rows[0]['ts']
    for r in rows[1:]:
        if r['ts'] - last_ts >= 1000:
            subsampled.append(r)
            last_ts = r['ts']
    return subsampled

def test_cusum_algo(rows):
    """
    CUSUM-algoritme — identiek aan de logica in prototype.ino.
    Simuleert productie-omstandigheden met 1s WDT interval.
    """
    rows = subsample_to_1s(rows)
    if not rows: return []
    
    EMA_WEIGHT = 32
    COOLDOWN_CYCLES = 8
    
    baseline = rows[0]['light']
    baseline_acc = baseline * EMA_WEIGHT
    cusum_pos = 0
    cusum_neg = 0
    cooldown = 0
    detections = []
    
    for row in rows:
        light = row['light']
        ts = row['ts']
        
        # Cooldown: agressieve baseline reset
        if cooldown > 0:
            cooldown -= 1
            baseline = light
            baseline_acc = baseline * EMA_WEIGHT
            cusum_pos = 0
            cusum_neg = 0
            continue
        
        # Regime-afhankelijke parameters
        if baseline <= 20:
            allowance = 1
            threshold = 4
        elif baseline <= 100:
            allowance = 2
            threshold = 6
        else:
            allowance = 1 + baseline // 200
            threshold = 3 + baseline // 50
        
        # CUSUM update
        diff = light - baseline
        new_pos = cusum_pos + diff - allowance
        cusum_pos = new_pos if new_pos > 0 else 0
        
        new_neg = cusum_neg - diff - allowance
        cusum_neg = new_neg if new_neg > 0 else 0
        
        if cusum_pos >= threshold or cusum_neg >= threshold:
            detections.append(ts)
            cooldown = COOLDOWN_CYCLES
            baseline = light
            baseline_acc = light * EMA_WEIGHT
            cusum_pos = 0
            cusum_neg = 0
        else:
            baseline_acc = baseline_acc - baseline + light
            baseline = baseline_acc // EMA_WEIGHT
    
    return detections

def test_old_algo(rows):
    """Oud drempel-algoritme ter vergelijking."""
    rows = subsample_to_1s(rows)
    if not rows: return []
    baseline = rows[0]['light']
    baseline_acc = baseline * 64
    detections = []
    cooldown = 0
    
    for row in rows:
        if cooldown > 0:
            cooldown -= 1
            continue
        light = row['light']
        ts = row['ts']
        dyn_threshold = 5 + (baseline // 64)
        if abs(light - baseline) > dyn_threshold:
            detections.append(ts)
            cooldown = 1  # oude COOLDOWN_MS=1000 / WDT=1000
            baseline = light
            baseline_acc = light * 64
        else:
            baseline_acc = baseline_acc - baseline + light
            baseline = baseline_acc // 64
    return detections


for f in files:
    filename = os.path.basename(f)
    try:
        rows = []
        presses = []
        with open(f, 'r') as csvfile:
            reader = csv.reader(csvfile)
            headers = next(reader, None)
            for row in reader:
                if len(row) < 6: continue
                ts = int(row[0])
                light = int(row[1])
                btn = int(row[5])
                rows.append({'ts': ts, 'light': light, 'btn': btn})
                if btn == 1023:
                    presses.append(ts)
        
        unique_presses = []
        for p in presses:
            if not unique_presses or p - unique_presses[-1] > 2000:
                unique_presses.append(p)
                
        old_detections = test_old_algo(rows)
        new_detections = test_cusum_algo(rows)
        
        subsampled = subsample_to_1s(rows)
        
        print(f"=== {filename} ===")
        print(f"  Samples: {len(rows)} → {len(subsampled)} (bij 1s WDT)")
        print(f"  Knopdruks:       {unique_presses}")
        print(f"  OUD (drempel):   {old_detections}  ({len(old_detections)} triggers)")
        print(f"  NIEUW (CUSUM):   {new_detections}  ({len(new_detections)} triggers)")
        
        # Evalueer: detectie binnen 5s voor knopdruk = correct
        for algo_name, dets in [("OUD", old_detections), ("NIEUW", new_detections)]:
            caught = 0
            fp = 0
            for d in dets:
                hit = any(p - 5000 <= d <= p + 2000 for p in unique_presses)
                if hit:
                    caught += 1
                else:
                    fp += 1
            missed = len(unique_presses) - min(caught, len(unique_presses))
            status = "✓" if missed == 0 and len(unique_presses) > 0 else "✗"
            print(f"    {algo_name}: {status} caught={caught} FP={fp} missed={missed}")
        print()
        
    except Exception as e:
        print(f"Error: {e}")
