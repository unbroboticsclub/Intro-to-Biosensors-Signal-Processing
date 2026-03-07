from machine import ADC, Pin
import time

sensor = ADC(Pin(26))

finger_threshold = 2000
finger_present = False

while True:
    value = sensor.read_u16()

    if not finger_present and value < finger_threshold:
        finger_present = True
        print("Finger detected")

    elif finger_present and value > finger_threshold:
        finger_present = False
        print("Finger removed")

    if finger_present:
        print(value)

    time.sleep(0.02)

