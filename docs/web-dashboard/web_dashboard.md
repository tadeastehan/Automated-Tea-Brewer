# Tea Brewer Web Dashboard

The Tea Brewer includes a phone-width web app for brewing on the same Wi-Fi network. It is one page with three tabs: Presets, Control, and Settings. Save it to the home screen and it opens like an app.

## Accessing the Dashboard

### Initial Setup (Captive Portal)

On first boot or after a WiFi reset, the Tea Brewer creates an Access Point (AP) for configuration:

1. **Connect to the AP** - Look for a WiFi network named `TeaBrewer` (or similar)
2. **Captive Portal** - A configuration page will automatically open
3. **Enter WiFi Credentials** - Provide your home WiFi network name and password
4. **Save & Connect** - The device will restart and connect to your network

### Accessing the Dashboard

Once connected to your WiFi network, access the dashboard via:

- **mDNS**: `http://teabrewer.local` (recommended)
- **IP Address**: Check your router or serial monitor for the assigned IP

## Dashboard Screenshot

![Tea Brewer Dashboard](dashboard_screenshot.png)

## Add to Home Screen

- **iPhone**: open `http://teabrewer.local` in Safari, then Share → Add to Home Screen. The icon is labeled Tea Brewer.
- **Android**: Chrome menu → Add to Home screen. The page includes a manifest, icons, and a service worker. iOS can save the local address directly. Android’s automatic install prompt also expects a secure page, so on the brewer’s own address use the browser menu.

`?demo=1` hides the Wi-Fi reset block.

## Features

### Presets
- **Six teas**, each with a name, temperature (75–100°C), and steep time
- **Save preset** stores the name on the brewer, separate from the older settings block, and stores temperature and steep time with the rest of the tea settings
- **Brew this** starts that cup and opens Control

### Control
- **Temperature**, brew state, and the current tea
- **Progress** while a brew is running
- **Temperature trend** drawn from readings while the page is open
- **Start** and **Stop**
- **Schedule** a brew for a time of day

### Settings
- **Idle position** — where the arm rests, and a control to move it there
- **Reset WiFi** — confirmation, then the brewer restarts into setup

## Technical Details

### API Endpoints

| Endpoint | Method | Description |
|----------|--------|-------------|
| `/` | GET | Web app HTML page |
| `/manifest.webmanifest` | GET | Home-screen manifest |
| `/icon-192.png`, `/icon-512.png` | GET | Home-screen icons |
| `/sw.js` | GET | Service worker (does not cache the page) |
| `/api/status` | GET | Current system status (JSON) |
| `/api/tea/:index` | GET | Tea name, color, temperature, and steep time |
| `/api/tea/:index` | POST | Save name, temperature, and steep time |
| `/api/brew` | POST | Start brewing |
| `/api/brew/stop` | POST | Stop brewing |
| `/api/schedule` | POST | Set scheduled brew |
| `/api/schedule/cancel` | POST | Cancel scheduled brew |
| `/api/settings/idle_position` | POST | Save idle position |
| `/api/motor/go_idle` | POST | Move to idle position |
| `/api/wifi/reset` | POST | Reset WiFi and restart |

### Network Features

- **mDNS (Bonjour)** - Access via `teabrewer.local`
- **HTTP Server** - Port 80
- **Auto-refresh** - Status updates every 1 second
- **Toast Notifications** - Visual feedback for all actions

### Browser Compatibility

The dashboard works on all modern browsers:
- Chrome / Edge
- Firefox
- Safari (macOS / iOS)
- Android browsers

## Toast Notifications

The dashboard provides visual feedback through toast notifications:

| Action | Message | Type |
|--------|---------|------|
| Save preset | "Preset saved" | Success |
| Start brew | "Brewing …" | Success |
| Stop brew | "Brewing stopped" | Warning |
| Set schedule | "Scheduled for HH:MM" | Success |
| Cancel schedule | "Schedule cancelled" | Warning |
| Save idle position | "Idle position saved" | Success |
| Go to idle | "Moving to idle" | Info |
| Reset WiFi | "Resetting Wi-Fi" | Warning |
| Any failure | "Could not …" | Error |
