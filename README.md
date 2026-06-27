# 🚁 Generating Drone Flight Paths

This tool generates mathematical curve patterns (helix, ellipse, figure8, vortex, sine_wave) as GPS waypoints for autonomous drone filming. Simply provide a subject's GPS coordinates and shot type, and the script outputs a Litchi-compatible CSV file ready for import.

---

## 📋 Step-by-Step Workflow

### 1. Run the Generator from the Command Line

Execute the script with your desired parameters — latitude, longitude, flight pattern shape, and shot type. The tool calculates the appropriate distance from the subject based on the shot type (e.g., `MS` = Medium Shot at ~146.7 feet).

```bash
python Shape_GeneratorV2.py --lat 39.2142447 --lon -77.7429306 --shape helix --shot-type MS
```

![Generator Screenshot 1](images/sc1.png)

The generator calculates waypoints with altitude ranging from 25–125 feet and applies smoothness for cinematic flight.

---

### 2. Review the Flight Plan Preview

After generation, the script displays a summary of the flight plan, including waypoint count, start/end positions, altitude range, speed, photo interval, and estimated flight time. The CSV file is automatically exported with a descriptive name (e.g., `helix_MS_32_waypoints.csv`).

![Generator Screenshot 2](images/sc2.png)

The output includes the exact number of waypoints generated, estimated flight duration, and a reminder of all available shapes and shot types.

---

### 3. Load the CSV into Litchi & Visualize

Import the generated CSV file into the **Litchi Mission Hub** or mobile app. The waypoints will appear as a flight path, allowing you to review the trajectory before flying. You'll see the complete path mapped around your subject location.

![Generator Screenshot 3](images/sc3.png)

Once loaded, you can inspect the flight path, adjust settings, and save the mission for field deployment.

---

## 🛸 Available Shapes

| Shape | Description |
|-------|-------------|
| `helix` | Ascending/descending spiral around subject |
| `ellipse` | Oval orbit at a fixed altitude |
| `figure8` | Figure-eight path crossing over the subject |
| `vortex` | Tightening or expanding spiral descent |
| `sine_wave` | Undulating path with smooth altitude changes |

---

## 📐 Shot Types & Distances

| Shot Type | Name | Approx. Distance |
|-----------|------|-----------------|
| `XLS` | Extreme Long Shot | ~400 ft |
| `LS` | Long Shot | ~280 ft |
| `MS` | Medium Shot | ~146.7 ft |
| `MCU` | Medium Close-Up | ~80 ft |
| `CU` | Close-Up | ~45 ft |

---

## 📁 Output

The script exports a Litchi-compatible CSV file named after the shape and shot type:

```
helix_MS_32_waypoints.csv
```

This file can be imported directly into the **Litchi Mission Hub** at [flylitchi.com](https://flylitchi.com) or loaded via the Litchi mobile app.
