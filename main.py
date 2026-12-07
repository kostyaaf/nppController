from machine import Pin, PWM, ADC, Timer
import time
import gc
import micropython

##### BLE ##########################################################
import bluetooth
from micropython import const
##### BLE ##########################################################

# Allocate buffer so any error inside an interrupt prints a readable traceback
micropython.alloc_emergency_exception_buf(100)

# --- Hardware Configuration ---
PWM_PIN = 22          
PositionCommandInput_PIN = 0
SecondCommandInput_PIN = 1
RedLED_PIN = 15
GreenLED_PIN = 14
RelayOut_PIN = 18
ANALOGA_PIN = 27
ANALOGB_PIN = 26
VBATTMEAS_PIN = 28

# --- GM NPP PWM Settings ---
PWM_FREQ = 200       # 200 Hz required by GM NPP actuators
PWM_SETTINGS_FILE = "/pwm_settings.txt"

def load_pwm_settings():
    closed_pct = 20
    open_pct = 80
    try:
        with open(PWM_SETTINGS_FILE, "r") as settings_file:
            parts = settings_file.read().strip().split(",")
        if len(parts) == 2:
            saved_closed = int(parts[0])
            saved_open = int(parts[1])
            if 0 <= saved_closed <= 100 and 0 <= saved_open <= 100:
                closed_pct = saved_closed
                open_pct = saved_open
    except (OSError, ValueError):
        pass
    return closed_pct, open_pct

DUTY_CLOSED_PCT, DUTY_OPEN_PCT = load_pwm_settings()
DUTY_CLOSED = int(DUTY_CLOSED_PCT * 65535 / 100)
DUTY_OPEN = int(DUTY_OPEN_PCT * 65535 / 100)

# Initialize hardware
led = Pin("LED", Pin.OUT)
PositionCommadnInput = Pin(PositionCommandInput_PIN, Pin.IN, Pin.PULL_UP)
SecondCommandInput = Pin(SecondCommandInput_PIN, Pin.IN, Pin.PULL_UP)
RedLED = Pin(RedLED_PIN, Pin.OUT, value=0)
GreenLED = Pin(GreenLED_PIN, Pin.OUT, value=0)
RelayOut = Pin(RelayOut_PIN, Pin.OUT, value=0)
relayOn = False
pwm = PWM(Pin(PWM_PIN))
pwm.freq(PWM_FREQ)

# Analog Inputs
AnalogA = ADC(Pin(ANALOGA_PIN))
analogAVolts = 0.00
AnalogB = ADC(Pin(ANALOGB_PIN))
analogBVolts = 0.00
VBattMeas = ADC(Pin(VBATTMEAS_PIN))
vBattVolts = 0.00
VREF = 3.3
# VBatt divider: R10 = 43 kOhm, R11 = 10 kOhm -> Multiplier = (43 + 10) / 10 = 5.3
VBATT_DIVIDER = 5.3
# Analog divider: Multiplier = (47 + 10) / 10 = 5.7
ANALOG_DIVIDER = 5.7

micropython.alloc_emergency_exception_buf(256)


#############################################################
# Heartbeat pin and base frequency
hb_pwm = PWM(GreenLED)
hb_pwm.freq(1000)

# Pre-computed brightness profile (%) for a ~1.1s double-beat cycle (updated every 20 ms)
BEAT_CURVE = [
    0, 15, 45, 85, 100, 75, 40, 15, 0,   # Beat 1 ("Lub")
    0, 0,                                # Short gap
    10, 35, 65, 50, 25, 5, 0,            # Beat 2 ("Dub")
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,  # Rest pause
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
]

##############################################################
# Heartbeat routine to show that the device is alive
def update_heartbeat(t):
    global hb_index
    if ble_uart.is_connected:
        hb_pwm.duty_u16(65535)
        return

    pct = BEAT_CURVE[hb_index]
    hb_pwm.duty_u16(int(((pct / 100.0) ** 2) * 65535))
    hb_index = (hb_index + 1) % len(BEAT_CURVE)

##############################################################
# Open valves and turn on built-in LED
def do_open_valves():
    global valve_open
    pwm.duty_u16(DUTY_OPEN)
    valve_open = True
    print(f"Valves: OPEN ({DUTY_OPEN_PCT}% duty @ 200 Hz)")
    ble_uart.send_status()
##############################################################
# Close valves and turn off built-in LED
def do_close_valves():
    global valve_open
    pwm.duty_u16(DUTY_CLOSED)
    valve_open = False
    print(f"Valves: CLOSED ({DUTY_CLOSED_PCT}% duty @ 200 Hz)")
    ble_uart.send_status()  

##############################################################
# Non-blocking routine for flashing the built-in LED
flash_timer = Timer(-1)
flash_step = 0

def _flash_step_cb(t):
    global flash_step
    if flash_step == 0:
        led.on()
        flash_step = 1
        flash_timer.init(period=100, mode=Timer.ONE_SHOT, callback=_flash_step_cb)
    elif flash_step == 1:
        led.off()
        flash_step = 2
        flash_timer.init(period=100, mode=Timer.ONE_SHOT, callback=_flash_step_cb)
    else:
        # Leave onboard LED solid ON when valves are open, OFF when closed
        led.value(1 if valve_open else 0)

def flash_led():
    global flash_step
    flash_timer.deinit()  # Cancel any in-progress flash if triggered again rapidly
    flash_step = 0
    led.off()
    flash_timer.init(period=100, mode=Timer.ONE_SHOT, callback=_flash_step_cb)

##############################################################
# Scheduled handler triggered safely outside hard-IRQ context
def process_button_press(_):
    if valve_open:
        do_close_valves()
    else:
        do_open_valves()
    flash_led()
    print(f"VBatt = {vBattVolts:.2f}V")
    # visualize_pwm(AnalogA, divider=ANALOG_DIVIDER)

##############################################################
# Hardware Pin Interrupt Callback (runs on falling edge of GP0)
DEBOUNCE_MS = 200
last_btn_tick = 0

def on_position_button_irq(pin):
    global last_btn_tick
    now = time.ticks_ms()
    if pin.value() == 0 and time.ticks_diff(now, last_btn_tick) > DEBOUNCE_MS:
        last_btn_tick = now
        micropython.schedule(process_button_press, 0)

##############################################################
# Averages multiple samples for VBatt measurement
def readVBattVoltage(t, samples=2):
    global vBattVolts
    total = 0
    for _ in range(samples):
        total += VBattMeas.read_u16()
        time.sleep_ms(1)
    avg_raw = total / samples
    vBattVolts = (avg_raw / 65535) * VREF * VBATT_DIVIDER    
    if ble_uart.is_connected:
        ble_uart.send_telemetry()
    return

##############################################################
# Averages multiple samples for Analog Measurement
def readAINVoltages(t, samples=2):
    global analogAVolts
    global analogBVolts
    totalA = 0
    totalB = 0
    for _ in range(samples):
        totalA += AnalogA.read_u16()
        totalB += AnalogB.read_u16()
        time.sleep_ms(1)
    analogAVolts = (totalA / samples / 65535) * VREF * ANALOG_DIVIDER    
    analogBVolts = (totalB / samples / 65535) * VREF * ANALOG_DIVIDER    
    if ble_uart.is_connected:
        ble_uart.send_telemetry()
    return

##############################################################
# Averages multiple samples from the specified ADC pin to filter noise
def read_sensor_voltage(adc_pin, divider, samples=10):
    if isinstance(adc_pin, int):
        adc_pin = ADC(Pin(adc_pin))

    total = 0
    for _ in range(samples):
        total += adc_pin.read_u16()
        time.sleep_ms(1)

    avg_raw = total / samples
    pin_voltage = (avg_raw / 65535) * VREF
    real_voltage = pin_voltage * divider
    return pin_voltage, real_voltage

##############################################################
# Captures 100 samples at 10 kHz (100 us/sample = 2 cycles @ 200 Hz)
# and prints an ASCII oscilloscope trace (# = HIGH, _ = LOW)
def visualize_pwm(adc_pin, divider=ANALOG_DIVIDER, samples=100):
    if isinstance(adc_pin, int):
        adc_pin = ADC(Pin(adc_pin))

    raw_buf = [0] * samples
    gc.collect()  # Prevent garbage collection jitter during 10 kHz capture

    next_tick = time.ticks_us()
    for i in range(samples):
        while time.ticks_diff(time.ticks_us(), next_tick) < 0:
            pass
        raw_buf[i] = adc_pin.read_u16()
        next_tick = time.ticks_add(next_tick, 100)  # 100 us = 10 kHz

    min_raw = min(raw_buf)
    max_raw = max(raw_buf)
    span = max_raw - min_raw
    v_low = (min_raw / 65535) * VREF * divider
    v_high = (max_raw / 65535) * VREF * divider

    if span < 1500:
        is_high = min_raw > 32767
        trace = ("#" if is_high else "_") * samples
        duty_pct = 100.0 if is_high else 0.0
    else:
        threshold = (min_raw + max_raw) // 2
        high_count = 0
        chars = []
        for val in raw_buf:
            if val >= threshold:
                chars.append("#")
                high_count += 1
            else:
                chars.append("_")
        trace = "".join(chars)
        duty_pct = (high_count / samples) * 100.0

    print(f"Raw: {min_raw}..{max_raw} (span {span}) | Low: {v_low:.2f}V | High: {v_high:.2f}V | Duty: {duty_pct:.1f}%")
    print(f"[{trace}]")

##############################################################
# Relay control routines (GP18)
def CommandRelayOn():
    global relayOn
    RelayOut.on()
    relayOn = True
    print("Relay: ON")
    ble_uart.send_telemetry()

def CommandRelayOff():
    global relayOn
    RelayOut.off()
    relayOn = False
    print("Relay: OFF")
    ble_uart.send_telemetry()

##### BLE ##########################################################
#############################################################
# Bluetooth Low Energy (Nordic UART Service)
_IRQ_CENTRAL_CONNECT = const(1)
_IRQ_CENTRAL_DISCONNECT = const(2)
_IRQ_GATTS_WRITE = const(3)

_UART_UUID = bluetooth.UUID("6E400001-B5A3-F393-E0A9-E50E24DCCA9E")
_UART_TX = (bluetooth.UUID("6E400003-B5A3-F393-E0A9-E50E24DCCA9E"), bluetooth.FLAG_NOTIFY)
_UART_RX = (bluetooth.UUID("6E400002-B5A3-F393-E0A9-E50E24DCCA9E"), bluetooth.FLAG_WRITE | bluetooth.FLAG_WRITE_NO_RESPONSE)
_UART_SERVICE = (_UART_UUID, (_UART_TX, _UART_RX))

# Little-endian 128-bit bytes for 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
_UART_UUID_BYTES = b"\x9e\xca\xdc\x24\x0e\xe5\xa9\xe0\x93\xf3\xa3\xb5\x01\x00\x40\x6e"

class NPPBluetooth:
    def __init__(self, name="NPP-Ctrl"):
        self._ble = bluetooth.BLE()
        self._ble.active(True)
        # print out the mac address
        _, mac = self._ble.config("mac")
        mac_str = ":".join("{:02X}".format(b) for b in bytes(mac))
        print("BLE MAC:", mac_str)
        self._ble.irq(self._irq)
        ((self._tx_handle, self._rx_handle),) = self._ble.gatts_register_services((_UART_SERVICE,))
        self._conn_handle = None
        self.is_connected = False

        # Single 31-byte advertising packet: Flags (3B) + Name (<=10B) + 128-bit NUS UUID (18B)
        name_bytes = name.encode("utf-8")[:8]
        self._adv_payload = (
            bytearray(b"\x02\x01\x06")
            + bytearray((len(name_bytes) + 1, 0x09))
            + name_bytes
            + bytearray(b"\x11\x07")
            + _UART_UUID_BYTES
        )
        self._advertise()

    def _advertise(self):
        self._ble.gap_advertise(100_000, self._adv_payload)

    def _irq(self, event, data):
        global hb_index
        if event == _IRQ_CENTRAL_CONNECT:
            self._conn_handle, _, _ = data
            self.is_connected = True
            hb_pwm.duty_u16(65535)  # Switch GreenLED solid ON immediately
            print("BLE: Client connected")

        elif event == _IRQ_CENTRAL_DISCONNECT:
            self._conn_handle = None
            self.is_connected = False
            hb_index = 0            # Reset pulse sequence cleanly
            print("BLE: Client disconnected")
            self._advertise()

        elif event == _IRQ_GATTS_WRITE:
            conn_handle, attr_handle = data
            if conn_handle == self._conn_handle and attr_handle == self._rx_handle:
                raw_cmd = self._ble.gatts_read(self._rx_handle)
                micropython.schedule(handle_ble_command, raw_cmd)

    def send(self, text):
        if self._conn_handle is not None:
            try:
                payload = (text + "\n").encode("utf-8")
                self._ble.gatts_notify(self._conn_handle, self._tx_handle, payload)  # type: ignore
            except OSError:
                pass

    def send_telemetry(self):
        v = 1 if valve_open else 0
        r = 1 if relayOn else 0
        di1 = 1 if PositionCommadnInput.value() == 0 else 0
        di2 = 1 if SecondCommandInput.value() == 0 else 0
        # Format: "v,r,vbatt,anaA,anaB,di1,di2"
        self.send(f"{v},{r},{vBattVolts:.2f},{analogAVolts:.2f},{analogBVolts:.2f},{di1},{di2}")
        print(f"{v},{r},{vBattVolts:.2f},{analogAVolts:.2f},{analogBVolts:.2f},{di1},{di2}")

    def send_status(self):
        self.send(f"PWM,{DUTY_CLOSED_PCT},{DUTY_OPEN_PCT}")
        self.send_telemetry()

##############################################################
# Scheduled handler for incoming BLE text commands
def set_pwm_duties(closed_pct, open_pct):
    global DUTY_CLOSED, DUTY_OPEN, DUTY_CLOSED_PCT, DUTY_OPEN_PCT
    DUTY_CLOSED_PCT = closed_pct
    DUTY_OPEN_PCT = open_pct
    DUTY_CLOSED = int(closed_pct * 65535 / 100)
    DUTY_OPEN = int(open_pct * 65535 / 100)

    try:
        with open(PWM_SETTINGS_FILE, "w") as settings_file:
            settings_file.write(f"{closed_pct},{open_pct}")
        print(f"PWM settings saved: CLOSED {closed_pct}%, OPEN {open_pct}%")
    except OSError as exc:
        print("PWM settings could not be saved:", exc)

    if valve_open:
        pwm.duty_u16(DUTY_OPEN)
    else:
        pwm.duty_u16(DUTY_CLOSED)
    ble_uart.send(f"PWM {closed_pct} {open_pct}")
    ble_uart.send_status()

def handle_ble_command(raw_bytes):
    cmd = raw_bytes.decode("utf-8", "ignore").strip().upper()
    if cmd in ("OPEN", "1", "ON"):
        do_open_valves()
        flash_led()
    elif cmd in ("CLOSE", "0", "OFF"):
        do_close_valves()
        flash_led()
    elif cmd in ("TOGGLE", "T"):
        if valve_open:
            do_close_valves()
        else:
            do_open_valves()
        flash_led()
    elif cmd in ("RELAY ON", "RON"):
        CommandRelayOn()
    elif cmd in ("RELAY OFF", "ROFF"):
        CommandRelayOff()
    elif cmd in ("STATUS", "S", "?"):
        ble_uart.send_telemetry()
    elif cmd.startswith("PWM "):
        parts = cmd.split()
        if len(parts) == 3:
            try:
                closed_pct = int(parts[1])
                open_pct = int(parts[2])
                if 0 <= closed_pct <= 100 and 0 <= open_pct <= 100:
                    set_pwm_duties(closed_pct, open_pct)
                    return
            except ValueError:
                pass
        ble_uart.send("ERR")
    else:
        ble_uart.send("ERR")
#!#### BLE ##########################################################


##############################################################
valve_open = False
hb_index = 0
last_hb_tick = time.ticks_ms()

ble_uart = NPPBluetooth(name="NPP-Ctrl")

# Timer -> Updates the heartbeat LED every 20 ms
heartbeat_timer = Timer(-1)
heartbeat_timer.init(period=20, mode=Timer.PERIODIC, callback=update_heartbeat)

# Timer -> Measure VBatt every 1s
vbatt_timer = Timer(-1)
vbatt_timer.init(
    period=1000, 
    mode=Timer.PERIODIC, 
    callback=readVBattVoltage
)

##############################################################
# Initialization Routine
# Start with valves closed on power-up
do_close_valves()
led.off()
RedLED.off()
CommandRelayOff()
# Visualize 200 Hz PWM signal on AnalogA
visualize_pwm(AnalogA, divider=ANALOG_DIVIDER)

# Enable button interrupt AFTER initial valve state and timers are ready
PositionCommadnInput.irq(trigger=Pin.IRQ_FALLING, handler=on_position_button_irq)

##############################################################
# Main loop
while True:
    time.sleep(0.1)