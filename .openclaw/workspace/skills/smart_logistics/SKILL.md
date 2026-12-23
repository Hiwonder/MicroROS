---
name: smart_logistics
description: "Smart logistics navigation skill. Flow: Query current location → Validate position → Send destination (add 'U,' prefix based on current location) → Loop query until arrival. Supported zones: start, A, B, C, drop1, drop2."
---

# Smart Logistics Navigation Skill

## ⚠️ No TTS

This robot has **no speaker / voice box**. Do not publish `/mission/finish`, do not use `use_tts` / `claw_tts` / edge-tts. Chat announcements only; control via services below.

## ⚠️ Environment Setup

Source `~/.bashrc` before executing commands:

```bash
bash -c 'source ~/.bashrc; <your-command>'
```

`.bashrc` already includes:
- ROS2 Humble environment
- Required workspaces（ros2_ws）

## Service Details

| Service | Type | Purpose |
|---------|------|---------|
| `/smart_logistics/get_location` | `std_srvs/srv/Trigger` | Query current location |
| `/smart_logistics/execute` | `interfaces/srv/SetString` | Send destination command |

## Supported Zones

- `start` - Starting point
- `A` - Zone A
- `B` - Zone B
- `C` - Zone C
- `drop1` - Drop-off zone 1
- `drop2` - Drop-off zone 2

## Complete Operation Flow (Agent Steps)

### Step 1: Query Current Location

```bash
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/get_location std_srvs/srv/Trigger "{}"'
```

**Example Response:**
```
success: true
message: "A"
```

### Step 2: Send Destination Based on Current Location

#### Case A: Currently at `start`

Send destination directly, **NO** `U,` prefix needed:

```bash
# From start to Zone A
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''A'\''}"'

# From start to Zone B
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''B'\''}"'

# From start to Zone C
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''C'\''}"'

# From start to drop1
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''drop1'\''}"'

# From start to drop2
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''drop2'\''}"'
```

#### Case B: Currently **NOT** at `start` (at A/B/C/drop1/drop2)

Must add `U,` prefix before destination, format: `U,<destination>`:

```bash
# From Zone A to Zone B
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''U,B'\''}"'

# From Zone B to Zone C
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''U,C'\''}"'

# From Zone C to start
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''U,start'\''}"'

# From Zone A to drop1
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''U,drop1'\''}"'

# From drop1 to drop2
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''U,drop2'\''}"'
```

### Step 3: ⭐ Loop Query Until Arrival (Mandatory!)

**Critical Rule: After sending destination, Agent MUST query location every second until confirming arrival!**

#### Method A: Agent Pseudocode (Recommended)

```python
# 1. Send destination
execute_service.call("{data: 'A'}")

# 2. Loop query location, once per second, until arrival
target = "A"
max_attempts = 30  # Max wait 30 seconds

for i in range(max_attempts):
    result = get_location_service.call("{}")
    current_location = extract_message(result)  # Extract 'A' from "message='A'"
    
    print(f"[{i+1}] 📍 Current location: {current_location}")
    
    if current_location == target:
        print("✅ Arrived at destination")
        break
    
    sleep(1)  # Wait 1 second before next query
```

#### Method B: Bash Script Example

```bash
source ~/.bashrc

TARGET="A"
echo "🎯 Waiting to arrive at: $TARGET"

for i in $(seq 1 30); do
    RESULT=$(ros2 service call /smart_logistics/get_location std_srvs/srv/Trigger "{}" 2>&1)
    # Extract location from "message='B'"
    LOC=$(echo "$RESULT" | grep -oP "message='\K[^']+")
    
    echo "[$i] 📍 Current location: $LOC"
    
    if [ "$LOC" == "$TARGET" ]; then
        echo "✅ Arrived!"
        break
    fi
    
    sleep 1
done
```

#### Method C: Manual Second-by-Second Query

```bash
# Second 1
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/get_location std_srvs/srv/Trigger "{}"'
# Returns: "message='start'" → Not there yet, continue

# Second 2
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/get_location std_srvs/srv/Trigger "{}"'
# Returns: "message='A'" → ✅ Arrived!
```

## Usage Examples

### Example 1: From Start to Zone A (with Loop Query)

```bash
# 1. Query current location → "message='start'"
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/get_location std_srvs/srv/Trigger "{}"'

# 2. Send destination (at start, send directly)
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''A'\''}"'
# Returns: "message='start → A'"

# 3. ⭐ Loop query until arrival
# Agent executes pseudocode:
target = "A"
while True:
    result = get_location()  # Query once per second
    if result == target:
        break  # Arrived
```

### Example 2: From Zone A to Zone B (with Loop Query)

```bash
# 1. Query current location → "message='A'"
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/get_location std_srvs/srv/Trigger "{}"'

# 2. Send destination (NOT at start, add U prefix)
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''U,B'\''}"'
# Returns: "message='A → B'"

# 3. ⭐ Loop query until arriving at B
# Execute once per second until returns "message='B'"
```

### Example 3: Continuous Movement (start → A → B → drop1)

```bash
# start → A
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''A'\''}"'
# ⭐ Loop query until returns "message='A'"

# A → B (add U prefix)
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''U,B'\''}"'
# ⭐ Loop query until returns "message='B'"

# B → drop1 (add U prefix)
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''U,drop1'\''}"'
# ⭐ Loop query until returns "message='drop1'"
```

## ⚠️ Critical Rules (Important!)

### Destination Format Rules

| Current Location | Destination Format | Example |
|------------------|-------------------|---------|
| `start` | `<destination>` | `A`, `B`, `C`, `drop1`, `drop2` |
| Other locations | `U,<destination>` | `U,A`, `U,B`, `U,start`, `U,drop1` |

### ⭐ Must Loop Query Location (Most Important!)

❌ **Wrong: No confirmation after sending**
```bash
# Only send, no query
ros2 service call /smart_logistics/execute ...
# Then proceed to next step immediately → Robot may not have arrived!
```

✅ **Correct: Query every second until confirmed arrival**
```bash
# 1. Send destination
ros2 service call /smart_logistics/execute ...

# 2. Loop query (pseudocode)
target = "<destination>"
for i in 1..30:  # Max wait 30 seconds
    current = get_location()
    print(f"[{i}] 📍 Current: {current}")
    if current == target:
        print("✅ Arrived!")
        break
    sleep(1)
```

### Common Mistakes

❌ **Forget U prefix when NOT at start**
✅ **Correct**: `U,B` not `B`

❌ **Wrongly add U prefix when at start**
✅ **Correct**: `A` not `U,A`

❌ **Proceed without waiting for arrival**
✅ **Correct**: Loop query `get_location` until returns target location

## Quick Reference

```bash
# Query location
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/get_location std_srvs/srv/Trigger "{}"'

# From start (send destination directly)
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''<destination>'\''}"'
# ⭐ Then loop query get_location until arrival

# From other locations (add U prefix)
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/execute interfaces/srv/SetString "{data: '\''U,<destination>'\''}"'
# ⭐ Then loop query get_location until arrival
```

## Integration with Other Skills

Works with `color_tack_pick`:
1. Use `smart_logistics` to navigate to target zone (A/B/C) → **⭐ Must loop query to confirm arrival**
2. Use `color_tack_pick` to pick object of corresponding color
3. Use `smart_logistics` to navigate to drop-off zone (drop1/drop2) → **⭐ Must loop query to confirm arrival**
4. Use `color_tack_pick` to place object
