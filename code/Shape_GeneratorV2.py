import numpy as np
import pandas as pd
import math
import json
import argparse
from typing import Tuple, List, Dict, Any


class DronePathGenerator:
    def __init__(self):
        # Shot distance definitions (in feet)
        self.shot_distances = {
            'XLS': {'distance': 880.0, 'frame_coverage': (1400.0, 400.0), 'subject_fill': 0.10},
            'LS': {'distance': 352.0, 'frame_coverage': (560.0, 160.0), 'subject_fill': 0.25},
            'MLS': {'distance': 220.0, 'frame_coverage': (350.0, 100.0), 'subject_fill': 0.40},
            'MS': {'distance': 146.7, 'frame_coverage': (233.3, 66.7), 'subject_fill': 0.60},
            'MCU': {'distance': 110.0, 'frame_coverage': (175.0, 50.0), 'subject_fill': 0.80},
            'CU': {'distance': 92.6, 'frame_coverage': (147.4, 42.1), 'subject_fill': 0.95}
        }

        # Smoothness definitions for each curve type
        self.curve_smoothness = {
            'helix': {'base_points': 16, 'smooth_multiplier': 2},
            'parabola': {'base_points': 12, 'smooth_multiplier': 1.5},
            'bezier': {'base_points': 20, 'smooth_multiplier': 3},
            'ellipse': {'base_points': 16, 'smooth_multiplier': 2},
            'hyperbola': {'base_points': 14, 'smooth_multiplier': 2},
            'figure8': {'base_points': 24, 'smooth_multiplier': 2.5},
            'corkscrew': {'base_points': 20, 'smooth_multiplier': 2},
            'sine_wave': {'base_points': 18, 'smooth_multiplier': 2},
            'vortex': {'base_points': 18, 'smooth_multiplier': 2},
            'cardioid': {'base_points': 20, 'smooth_multiplier': 2}
        }

    def feet_to_meters(self, feet: float) -> float:
        """Convert feet to meters"""
        return feet * 0.3048

    def meters_to_feet(self, meters: float) -> float:
        """Convert meters to feet"""
        return meters / 0.3048

    def add_distance_to_gps(self, lat: float, lon: float, distance_m: float, bearing_deg: float) -> Tuple[float, float]:
        """Add distance in meters at a bearing to GPS coordinates"""
        # Earth's radius in meters
        R = 6378137.0

        # Convert to radians
        lat_rad = math.radians(lat)
        lon_rad = math.radians(lon)
        bearing_rad = math.radians(bearing_deg)

        # Calculate new latitude
        new_lat_rad = math.asin(
            math.sin(lat_rad) * math.cos(distance_m / R) +
            math.cos(lat_rad) * math.sin(distance_m / R) * math.cos(bearing_rad)
        )

        # Calculate new longitude
        new_lon_rad = lon_rad + math.atan2(
            math.sin(bearing_rad) * math.sin(distance_m / R) * math.cos(lat_rad),
            math.cos(distance_m / R) - math.sin(lat_rad) * math.sin(new_lat_rad)
        )

        return math.degrees(new_lat_rad), math.degrees(new_lon_rad)

    def generate_helix(self, center_lat: float, center_lon: float, shot_type: str,
                       altitude_start: float = 25, altitude_end: float = 125,
                       turns: float = 2, smoothness: float = 1.0) -> List[Dict]:
        """Generate helix/spiral pattern"""
        base_distance = self.shot_distances[shot_type]['distance']
        radius_m = self.feet_to_meters(base_distance)

        # Calculate number of waypoints based on smoothness
        curve_def = self.curve_smoothness['helix']
        num_points = int(curve_def['base_points'] * curve_def['smooth_multiplier'] * smoothness)

        waypoints = []
        t_values = np.linspace(0, turns * 2 * np.pi, num_points)

        for i, t in enumerate(t_values):
            # Calculate position in local coordinates
            x_local = radius_m * math.cos(t)
            y_local = radius_m * math.sin(t)

            # Convert to bearing and distance
            distance = math.sqrt(x_local ** 2 + y_local ** 2)
            bearing = math.degrees(math.atan2(x_local, y_local))  # Note: atan2(x,y) for bearing

            # Calculate GPS coordinates
            lat, lon = self.add_distance_to_gps(center_lat, center_lon, distance, bearing)

            # Calculate altitude (linear interpolation with helix progression)
            altitude = altitude_start + (altitude_end - altitude_start) * (i / (num_points - 1))

            # Calculate heading (tangent to the spiral)
            heading = (math.degrees(t) + 90) % 360

            waypoint = self.create_waypoint(lat, lon, altitude, heading, shot_type, i)
            waypoints.append(waypoint)

        return waypoints

    def generate_ellipse(self, center_lat: float, center_lon: float, shot_type: str,
                         altitude_start: float = 25, altitude_end: float = 125,
                         eccentricity: float = 0.5, smoothness: float = 1.0) -> List[Dict]:
        """Generate elliptical orbit pattern"""
        base_distance = self.shot_distances[shot_type]['distance']

        # Semi-major and semi-minor axes
        a = self.feet_to_meters(base_distance)  # Semi-major axis
        b = a * (1 - eccentricity)  # Semi-minor axis

        curve_def = self.curve_smoothness['ellipse']
        num_points = int(curve_def['base_points'] * curve_def['smooth_multiplier'] * smoothness)

        waypoints = []
        t_values = np.linspace(0, 2 * np.pi, num_points)

        for i, t in enumerate(t_values):
            # Ellipse in local coordinates
            x_local = a * math.cos(t)
            y_local = b * math.sin(t)

            distance = math.sqrt(x_local ** 2 + y_local ** 2)
            bearing = math.degrees(math.atan2(x_local, y_local))

            lat, lon = self.add_distance_to_gps(center_lat, center_lon, distance, bearing)

            # Altitude varies with ellipse position for dynamic effect
            altitude_variation = 20 * math.sin(2 * t)  # ±20 feet variation
            altitude = altitude_start + (altitude_end - altitude_start) * (i / (num_points - 1)) + altitude_variation

            # Heading points toward center (subject-focused)
            heading = (bearing + 180) % 360

            waypoint = self.create_waypoint(lat, lon, altitude, heading, shot_type, i)
            waypoints.append(waypoint)

        return waypoints

    def generate_figure8(self, center_lat: float, center_lon: float, shot_type: str,
                         altitude_start: float = 25, altitude_end: float = 125,
                         smoothness: float = 1.0) -> List[Dict]:
        """Generate figure-8/lemniscate pattern"""
        base_distance = self.shot_distances[shot_type]['distance']
        scale = self.feet_to_meters(base_distance * 0.7)  # Slightly smaller for figure-8

        curve_def = self.curve_smoothness['figure8']
        num_points = int(curve_def['base_points'] * curve_def['smooth_multiplier'] * smoothness)

        waypoints = []
        t_values = np.linspace(0, 2 * np.pi, num_points)

        for i, t in enumerate(t_values):
            # Lemniscate (figure-8) equations
            denominator = 1 + math.sin(t) ** 2
            x_local = scale * math.cos(t) / denominator
            y_local = scale * math.sin(t) * math.cos(t) / denominator

            distance = math.sqrt(x_local ** 2 + y_local ** 2)
            bearing = math.degrees(math.atan2(x_local, y_local))

            lat, lon = self.add_distance_to_gps(center_lat, center_lon, distance, bearing)

            # Altitude oscillates with figure-8 pattern
            altitude = altitude_start + (altitude_end - altitude_start) * (i / (num_points - 1))
            altitude += 15 * math.sin(4 * t)  # Oscillation matching the figure-8

            # Dynamic heading for smooth transitions
            heading = math.degrees(t * 2) % 360

            waypoint = self.create_waypoint(lat, lon, altitude, heading, shot_type, i)
            waypoints.append(waypoint)

        return waypoints

    def generate_vortex(self, center_lat: float, center_lon: float, shot_type: str,
                        altitude_start: float = 25, altitude_end: float = 125,
                        turns: float = 3, smoothness: float = 1.0) -> List[Dict]:
        """Generate vortex/tornado pattern (decreasing radius spiral)"""
        max_distance = self.shot_distances[shot_type]['distance']
        min_distance = max_distance * 0.3  # End at 30% of original distance

        curve_def = self.curve_smoothness['vortex']
        num_points = int(curve_def['base_points'] * curve_def['smooth_multiplier'] * smoothness)

        waypoints = []
        t_values = np.linspace(0, turns * 2 * np.pi, num_points)

        for i, t in enumerate(t_values):
            # Decreasing radius as we spiral inward
            progress = i / (num_points - 1)
            radius_feet = max_distance - (max_distance - min_distance) * progress ** 2  # Quadratic decay
            radius_m = self.feet_to_meters(radius_feet)

            x_local = radius_m * math.cos(t)
            y_local = radius_m * math.sin(t)

            distance = math.sqrt(x_local ** 2 + y_local ** 2)
            bearing = math.degrees(math.atan2(x_local, y_local))

            lat, lon = self.add_distance_to_gps(center_lat, center_lon, distance, bearing)

            # Altitude increases as radius decreases (funnel effect)
            altitude = altitude_start + (altitude_end - altitude_start) * progress

            # Heading follows the spiral
            heading = (math.degrees(t) + 90) % 360

            waypoint = self.create_waypoint(lat, lon, altitude, heading, shot_type, i)
            waypoints.append(waypoint)

        return waypoints

    def generate_sine_wave(self, center_lat: float, center_lon: float, shot_type: str,
                           altitude_start: float = 25, altitude_end: float = 125,
                           amplitude_factor: float = 0.3, frequency: float = 2,
                           direction_deg: float = 0, smoothness: float = 1.0) -> List[Dict]:
        """Generate sine wave pattern for following roads/rivers"""
        base_distance = self.shot_distances[shot_type]['distance']
        amplitude = self.feet_to_meters(base_distance * amplitude_factor)
        length = self.feet_to_meters(base_distance * 2)  # Total path length

        curve_def = self.curve_smoothness['sine_wave']
        num_points = int(curve_def['base_points'] * curve_def['smooth_multiplier'] * smoothness)

        waypoints = []
        t_values = np.linspace(0, 2 * np.pi, num_points)

        for i, t in enumerate(t_values):
            # Forward movement with oscillation
            x_forward = length * t / (2 * np.pi)
            y_oscillation = amplitude * math.sin(frequency * t)

            # Rotate based on direction
            direction_rad = math.radians(direction_deg)
            x_local = x_forward * math.cos(direction_rad) - y_oscillation * math.sin(direction_rad)
            y_local = x_forward * math.sin(direction_rad) + y_oscillation * math.cos(direction_rad)

            distance = math.sqrt(x_local ** 2 + y_local ** 2)
            bearing = math.degrees(math.atan2(x_local, y_local))

            lat, lon = self.add_distance_to_gps(center_lat, center_lon, distance, bearing)

            # Altitude follows sine wave too
            altitude = altitude_start + (altitude_end - altitude_start) * (i / (num_points - 1))
            altitude += 10 * math.sin(frequency * t)  # Small altitude oscillation

            # Heading follows the path direction
            heading = (direction_deg + 15 * math.sin(frequency * t)) % 360

            waypoint = self.create_waypoint(lat, lon, altitude, heading, shot_type, i)
            waypoints.append(waypoint)

        return waypoints

    def create_waypoint(self, lat: float, lon: float, altitude_ft: float,
                        heading: float, shot_type: str, index: int) -> Dict:
        """Create a waypoint dictionary matching Litchi CSV format"""
        return {
            'latitude': round(lat, 8),
            'longitude': round(lon, 8),
            'altitude(ft)': int(altitude_ft),
            'heading(deg)': int(heading) % 360,
            'curvesize(ft)': 10.0,  # Smooth curves
            'rotationdir': 0,  # Shortest rotation
            'gimbalmode': 2,  # Focus POI
            'gimbalpitchangle': -15.0,  # Slight downward angle
            'actiontype1': 1,  # Photo
            'actionparam1': 0,
            'actiontype2': -1,  # No action
            'actionparam2': 0,
            'altitudemode': 0,  # Above ground
            'speed(m/s)': 3,  # 3 m/s for smooth movement
            'poi_latitude': 0.0,  # Will be set to subject location
            'poi_longitude': 0.0,  # Will be set to subject location
            'poi_altitude(ft)': 6.0,  # Subject at 6 feet height
            'poi_altitudemode': 0,
            'photo_timeinterval': 2,  # Photo every 2 seconds
            'photo_distinterval': 0
        }

    def set_poi_for_waypoints(self, waypoints: List[Dict], center_lat: float, center_lon: float) -> List[Dict]:
        """Set Point of Interest (subject location) for all waypoints"""
        for waypoint in waypoints:
            waypoint['poi_latitude'] = center_lat
            waypoint['poi_longitude'] = center_lon
        return waypoints

    def generate_flight_plan(self, center_lat: float, center_lon: float,
                             curve_type: str, shot_type: str,
                             altitude_start: float = 25, altitude_end: float = 125,
                             smoothness: float = 1.0, **kwargs) -> List[Dict]:
        """Generate complete flight plan for specified curve and shot type"""

        print(f"Planning {curve_type} pattern for {shot_type} shot")
        print(f"Subject location: {center_lat:.6f}, {center_lon:.6f}")
        print(f"Distance constraint: {self.shot_distances[shot_type]['distance']} feet")
        print(f"Altitude range: {altitude_start}-{altitude_end} feet")
        print(f"Smoothness factor: {smoothness}x")

        # Generate waypoints based on curve type
        if curve_type == 'helix':
            waypoints = self.generate_helix(center_lat, center_lon, shot_type,
                                            altitude_start, altitude_end,
                                            kwargs.get('turns', 2), smoothness)
        elif curve_type == 'ellipse':
            waypoints = self.generate_ellipse(center_lat, center_lon, shot_type,
                                              altitude_start, altitude_end,
                                              kwargs.get('eccentricity', 0.5), smoothness)
        elif curve_type == 'figure8':
            waypoints = self.generate_figure8(center_lat, center_lon, shot_type,
                                              altitude_start, altitude_end, smoothness)
        elif curve_type == 'vortex':
            waypoints = self.generate_vortex(center_lat, center_lon, shot_type,
                                             altitude_start, altitude_end,
                                             kwargs.get('turns', 3), smoothness)
        elif curve_type == 'sine_wave':
            waypoints = self.generate_sine_wave(center_lat, center_lon, shot_type,
                                                altitude_start, altitude_end,
                                                kwargs.get('amplitude_factor', 0.3),
                                                kwargs.get('frequency', 2),
                                                kwargs.get('direction_deg', 0), smoothness)
        else:
            raise ValueError(f"Unsupported curve type: {curve_type}")

        # Set POI (subject) for all waypoints
        waypoints = self.set_poi_for_waypoints(waypoints, center_lat, center_lon)

        print(f"Generated {len(waypoints)} waypoints")
        return waypoints

    def export_to_csv(self, waypoints: List[Dict], filename: str = None) -> str:
        """Export waypoints to Litchi-compatible CSV"""
        if not filename:
            filename = f"drone_path_{len(waypoints)}_waypoints.csv"

        df = pd.DataFrame(waypoints)
        df.to_csv(filename, index=False)

        print(f"Exported to {filename}")
        return filename

    def preview_plan(self, waypoints: List[Dict]) -> None:
        """Print a preview of the flight plan"""
        print(f"\n=== FLIGHT PLAN PREVIEW ===")
        print(f"Total waypoints: {len(waypoints)}")

        if waypoints:
            first = waypoints[0]
            last = waypoints[-1]

            print(f"Start: {first['latitude']:.6f}, {first['longitude']:.6f} @ {first['altitude(ft)']}ft")
            print(f"End: {last['latitude']:.6f}, {last['longitude']:.6f} @ {last['altitude(ft)']}ft")
            print(
                f"Altitude range: {min(w['altitude(ft)'] for w in waypoints)}-{max(w['altitude(ft)'] for w in waypoints)} feet")
            print(f"Speed: {first['speed(m/s)']} m/s")
            print(f"Photo interval: {first['photo_timeinterval']} seconds")

            # Estimate flight time
            estimated_time = len(waypoints) * 3  # Rough estimate at 3 m/s
            print(f"Estimated flight time: {estimated_time // 60}:{estimated_time % 60:02d}")


def parse_arguments():
    """Parse command line arguments"""
    parser = argparse.ArgumentParser(
        description='Generate mathematical curves as GPS waypoints for drone filming',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
Examples:
  python drone_path_generator.py --lat 40.7829 --lon -73.9654 --shape helix --shot-type MS
  python drone_path_generator.py --lat 34.0522 --lon -118.2437 --shape figure8 --shot-type LS --smoothness 2.0
  python drone_path_generator.py  # Interactive mode
        """
    )

    parser.add_argument('--lat', type=float, help='Subject latitude')
    parser.add_argument('--lon', type=float, help='Subject longitude')
    parser.add_argument('--shape', type=str, choices=['helix', 'ellipse', 'figure8', 'vortex', 'sine_wave'],
                        help='Flight pattern shape')
    parser.add_argument('--shot-type', type=str, default='MS',
                        choices=['CU', 'MCU', 'MS', 'MLS', 'LS', 'XLS'],
                        help='Shot type (determines distance from subject)')
    parser.add_argument('--start-alt', type=float, default=25, help='Starting altitude in feet (default: 25)')
    parser.add_argument('--max-alt', type=float, default=125, help='Maximum altitude in feet (default: 125)')
    parser.add_argument('--smoothness', type=float, default=1.0,
                        help='Smoothness factor 0.5-3.0 (default: 1.0)')
    parser.add_argument('--output', type=str, help='Output CSV filename')

    return parser.parse_args()


def interactive_flight_planner():
    """Interactive interface for creating flight plans"""
    generator = DronePathGenerator()

    print("=== DRONE FLIGHT PATH GENERATOR ===")
    print("Generate mathematical curves as GPS waypoints for drone filming")

    # Get subject GPS coordinates
    print("\n1. Subject GPS Coordinates:")
    try:
        lat = float(input("Enter subject latitude (e.g., 40.7128): "))
        lon = float(input("Enter subject longitude (e.g., -74.0060): "))
    except ValueError:
        print("Invalid coordinates. Using default NYC coordinates.")
        lat, lon = 40.7128, -74.0060

    # Choose shot type
    print("\n2. Shot Type (determines distance from subject):")
    for i, (shot, info) in enumerate(generator.shot_distances.items(), 1):
        print(f"  {i}. {shot}: {info['distance']:.1f}ft (subject fills {info['subject_fill'] * 100:.0f}% of frame)")

    try:
        shot_choice = int(input("Choose shot type (1-6): ")) - 1
        shot_type = list(generator.shot_distances.keys())[shot_choice]
    except (ValueError, IndexError):
        shot_type = 'MS'
        print("Invalid choice. Using Medium Shot (MS).")

    # Choose curve type
    print("\n3. Flight Pattern:")
    curves = ['helix', 'ellipse', 'figure8', 'vortex', 'sine_wave']
    for i, curve in enumerate(curves, 1):
        print(f"  {i}. {curve.title()}")

    try:
        curve_choice = int(input("Choose pattern (1-5): ")) - 1
        curve_type = curves[curve_choice]
    except (ValueError, IndexError):
        curve_type = 'helix'
        print("Invalid choice. Using Helix.")

    # Altitude constraints
    print("\n4. Altitude Constraints:")
    try:
        alt_start = float(input("Starting altitude (feet, default 25): ") or "25")
        alt_end = float(input("Ending altitude (feet, default 125): ") or "125")
    except ValueError:
        alt_start, alt_end = 25, 125

    # Smoothness
    print("\n5. Smoothness (more waypoints = smoother flight):")
    try:
        smoothness = float(input("Smoothness factor (0.5-3.0, default 1.0): ") or "1.0")
        smoothness = max(0.5, min(3.0, smoothness))
    except ValueError:
        smoothness = 1.0

    # Generate flight plan
    print(f"\nGenerating {curve_type} pattern...")
    waypoints = generator.generate_flight_plan(
        lat, lon, curve_type, shot_type,
        alt_start, alt_end, smoothness
    )

    # Preview and export
    generator.preview_plan(waypoints)

    export = input("\nExport to CSV? (y/n): ").lower().startswith('y')
    if export:
        filename = input("Filename (press enter for auto): ") or None
        generator.export_to_csv(waypoints, filename)

    return waypoints


if __name__ == "__main__":
    # Parse command line arguments
    args = parse_arguments()

    # Check if running in command line mode or interactive mode
    if args.lat is not None and args.lon is not None and args.shape is not None:
        # Command line mode
        print("=== COMMAND LINE MODE ===")
        generator = DronePathGenerator()

        print(f"Generating {args.shape} pattern at coordinates ({args.lat}, {args.lon})")

        waypoints = generator.generate_flight_plan(
            center_lat=args.lat,
            center_lon=args.lon,
            curve_type=args.shape,
            shot_type=args.shot_type,
            altitude_start=args.start_alt,
            altitude_end=args.max_alt,
            smoothness=args.smoothness
        )

        generator.preview_plan(waypoints)

        # Auto-export in command line mode
        filename = args.output or f"{args.shape}_{args.shot_type}_{len(waypoints)}_waypoints.csv"
        generator.export_to_csv(waypoints, filename)

    else:
        # Interactive mode
        print("=== INTERACTIVE MODE ===")
        waypoints = interactive_flight_planner()

    print("\n" + "=" * 60)
    print("AVAILABLE SHAPES:", ', '.join(['helix', 'ellipse', 'figure8', 'vortex', 'sine_wave']))
    print("AVAILABLE SHOTS: CU, MCU, MS, MLS, LS, XLS")
    print("EXAMPLE COMMAND:")
    print("python drone_path_generator.py --lat 40.7829 --lon -73.9654 --shape helix --shot-type MS")
    print("=" * 60)