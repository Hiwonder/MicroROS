---
name: color_tack_pick
description: "Smart logistics color pick skill. Flow: Source environment → Trigger pick (red/green/blue) → Trigger place. Direct ros2 service call commands."
---

# Smart Logistics Color Pick & Place Skill

## ⚠️ Environment Setup

Source `~/.bashrc` before executing any command:

```bash
bash -c 'source ~/.bashrc; <your-command>'
```

`.bashrc` already includes:
- ROS2 Humble environment
- Required workspaces (ros2_ws)

## Service Details

| Service | Type | Purpose |
|---------|------|---------|
| `/smart_logistics/pick` | `interfaces/srv/SetString` | Pick object by color |
| `/smart_logistics/place` | `std_srvs/srv/Trigger` | Execute place action |

## Supported Colors

- `red` - Red
- `green` - Green
- `blue` - Blue

## Complete Operation Flow (Agent Steps)

### Step 1: Pick Object by Color

```bash
# Pick red object
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/pick interfaces/srv/SetString "{data: '\''red'\''}"'

# Pick green object
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/pick interfaces/srv/SetString "{data: '\''green'\''}"'

# Pick blue object
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/pick interfaces/srv/SetString "{data: '\''blue'\''}"'
```

### Step 2: Execute Place Action

```bash
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/place std_srvs/srv/Trigger "{}"'
```

## Usage Examples

### Example 1: Pick Red Object and Place

```bash
# 1. Pick red object
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/pick interfaces/srv/SetString "{data: '\''red'\''}"'
# Returns: success=True, message='picking red'

# 2. Move to drop-off position (controlled by other nodes)

# 3. Execute place
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/place std_srvs/srv/Trigger "{}"'
# Returns: success=True, message='placing'
```

### Example 2: Continuous Pick Different Colors

```bash
# Pick red
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/pick interfaces/srv/SetString "{data: '\''red'\''}"'
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/place std_srvs/srv/Trigger "{}"'

# Pick green
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/pick interfaces/srv/SetString "{data: '\''green'\''}"'
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/place std_srvs/srv/Trigger "{}"'

# Pick blue
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/pick interfaces/srv/SetString "{data: '\''blue'\''}"'
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/place std_srvs/srv/Trigger "{}"'
```

## Common Mistakes

❌ **Color typo** → Service may fail or pick wrong object
✅ **Correct**: `red`, `green`, `blue` (lowercase)

❌ **Not sourcing ~/.bashrc** → `interfaces/srv/SetString` type not found or wrong ROS_DOMAIN_ID
✅ **Correct**: Always `source ~/.bashrc` first

## Integration with Other Skills

Works with `ros2-cam-subscribe`:
1. Use camera to capture image and confirm object color
2. Call this skill to pick corresponding color
3. Move to target location and place

Works with `smart_logistics`:
1. Use `smart_logistics` to navigate to zone (A/B/C) where objects are located
2. Use `color_tack_pick` to pick object
3. Use `smart_logistics` to navigate to drop-off zone (drop1/drop2)
4. Use `color_tack_pick` to place object

## Quick Reference

```bash
# Pick by color
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/pick interfaces/srv/SetString "{data: '\''<color>'\''}"'

# Place object
bash -c 'source ~/.bashrc; ros2 service call /smart_logistics/place std_srvs/srv/Trigger "{}"'
```
