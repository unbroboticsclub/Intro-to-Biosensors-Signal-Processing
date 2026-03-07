from machine import ADC, Pin
import time

sensor = ADC(Pin(26))

# -------------------------
# Finger detection settings
# -------------------------
detect_threshold = 2000
remove_threshold = 30000

finger_present = False

window_size = 8
samples = [sensor.read_u16()] * window_size
index = 0

remove_start = None
remove_delay_ms = 1200

# -------------------------
# Beat / BPM settings
# -------------------------
beat_high_threshold = 1500
beat_low_threshold = 500
cooldown_ms = 500

last_beat_time = 0
beat_active = False

intervals = []

while True:
    raw = sensor.read_u16()

    # moving average
    samples[index] = raw
    index = (index + 1) % window_size
    value = sum(samples) // window_size

    now = time.ticks_ms()

    # -------------------------
    # Finger detection
    # -------------------------
    if not finger_present and value < detect_threshold:
        finger_present = True
        remove_start = None
        last_beat_time = 0
        beat_active = False
        intervals = []
        print("Finger detected")

    elif finger_present:
        if value > remove_threshold:
            if remove_start is None:
                remove_start = now
            elif time.ticks_diff(now, remove_start) >= remove_delay_ms:
                finger_present = False
                remove_start = None
                last_beat_time = 0
                beat_active = False
                intervals = []
                print("Finger removed")
        else:
            remove_start = None

    # -------------------------
    # Beat detection + BPM
    # -------------------------
    if finger_present:
        if not beat_active and value > beat_high_threshold:
            if time.ticks_diff(now, last_beat_time) > cooldown_ms:
                if last_beat_time != 0:
                    interval = time.ticks_diff(now, last_beat_time)
                    bpm = 60000 / interval

                    if 40 <= bpm <= 180:
                        intervals.append(interval)
                        if len(intervals) > 5:
                            intervals.pop(0)

                        avg_interval = sum(intervals) / len(intervals)
                        avg_bpm = 60000 / avg_interval
                        print("BPM =", round(avg_bpm))

                last_beat_time = now
                beat_active = True

        elif beat_active and value < beat_low_threshold:
            beat_active = False

    time.sleep(0.01)
