# Angle Mapping Configuration

## Communication Protocol

The system now uses **degrees** for communication instead of raw pulsewidths.

### Channel 0 (Rotation) - GPIO 40
- **Angle Range**: 0° to 180°
- **Mapping**: Linear
  - 0° → 500μs
  - 90° → 1500μs
  - 180° → 2500μs
- **Formula**: `pulsewidth = 500 + (angle * 2000 / 180)`

### Channel 1 (Elevation) - GPIO 42
- **Angle Range**: 0° to 90°
- **Mapping**: Inverted
  - 0° → 1500μs
  - 45° → 1000μs
  - 90° → 500μs
- **Formula**: `pulsewidth = 1500 - (angle * 1000 / 90)`

## Serial Command Format

### Angle Commands (New)
```
90.0 45.0        # CH0=90°, CH1=45°
CH0:90.0 CH1:45.0
CH0:120.5
CH1:30.0
```

### Legacy Pulsewidth Commands (Still Supported)
```
1500 1000        # CH0=1500us, CH1=1000us
CH0:1500 CH1:1000
```

The parser automatically detects whether you're sending angles (0-200 range) or pulsewidths (>200 range).

## Python Script

Run the sweep test:
```bash
python servo_control.py
```

The script now sweeps:
- CH0: 0° to 180° and back
- CH1: 0° to 90° and back

## Testing

1. **Flash the ESP32**:
   ```bash
   idf.py build flash monitor
   ```

2. **Run Python script**:
   ```bash
   python servo_control.py
   ```

3. **Manual angle commands** (via serial monitor):
   ```
   90 45      # Center both servos
   0 0        # CH0 min, CH1 horizontal (1500us)
   180 90     # CH0 max, CH1 vertical down (500us)
   ```

## Implementation Details

### ESP32 Firmware
- `servo_thread_set_target_angle()`: New function to set angles
- `servo_thread_set_target_pulsewidth()`: Legacy function still available
- Automatic angle-to-pulsewidth conversion with clamping

### Python Script
- Sends angles as floats (e.g., "90.5 45.2")
- Step sizes: 1.0° for CH0, 0.5° for CH1
- Update rate: 50Hz default
