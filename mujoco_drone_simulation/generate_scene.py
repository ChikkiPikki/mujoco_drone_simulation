import xml.etree.ElementTree as ET
from xml.dom import minidom
import math
import os

class MuJoCoMultiDroneGenerator:
    def __init__(self):
        self.hover_thrust = 3.2495625
        
    def create_multi_drone_xml(self, num_drones, formation="grid", spacing=1.0, output_file="multi_drone_scene.xml"):
        """
        Generate MuJoCo XML for multiple drones
        
        Args:
            num_drones (int): Number of drones to create
            formation (str): Formation type - 'grid', 'circle', 'line', 'random'
            spacing (float): Distance between drones
            output_file (str): Output XML filename
        """
        
        # Create root element
        root = ET.Element("mujoco", model=f"Multi-Drone Scene ({num_drones} drones)")
        
        # Add compiler settings
        compiler = ET.SubElement(root, "compiler")
        compiler.set("autolimits", "true")
        compiler.set("assetdir", "assets")
        
        # Add simulation options
        option = ET.SubElement(root, "option")
        option.set("timestep", "0.01")
        option.set("density", "1.225")
        option.set("viscosity", "1.8e-5")
        
        # Add statistics
        statistic = ET.SubElement(root, "statistic")
        extent = max(6, math.sqrt(num_drones) * spacing * 2)
        statistic.set("center", "0 0 0.1")
        statistic.set("extent", str(extent))
        statistic.set("meansize", ".05")
        
        # Add visual settings
        visual = ET.SubElement(root, "visual")
        headlight = ET.SubElement(visual, "headlight")
        headlight.set("diffuse", "0.6 0.6 0.6")
        headlight.set("ambient", "0.3 0.3 0.3")
        headlight.set("specular", "0 0 0")
        
        rgba = ET.SubElement(visual, "rgba")
        rgba.set("haze", "0.15 0.25 0.35 1")
        
        global_vis = ET.SubElement(visual, "global")
        global_vis.set("azimuth", "-20")
        global_vis.set("elevation", "-20")
        global_vis.set("ellipsoidinertia", "true")
        global_vis.set("offwidth", "1080")
        global_vis.set("offheight", "1200")
        
        
        # Add default classes
        self._add_default_classes(root)
        
        # Add assets
        self._add_assets(root)
        
        # Add worldbody with drones
        worldbody = ET.SubElement(root, "worldbody")
        
        # Add lighting and ground
        light = ET.SubElement(worldbody, "light")
        light.set("pos", "0 0 1.5")
        light.set("dir", "0 0 -1")
        light.set("directional", "true")
        
        floor = ET.SubElement(worldbody, "geom")
        floor.set("name", "floor")
        floor.set("size", "0 0 0.05")
        floor.set("type", "plane")
        floor.set("material", "groundplane")
        
        # Generate drone positions
        positions = self._generate_positions(num_drones, formation, spacing)
        
        # Add drones
        for i, pos in enumerate(positions):
            self._add_drone(worldbody, i, pos)
        
        # Add actuators
        actuator = ET.SubElement(root, "actuator")
        for i in range(num_drones):
            self._add_drone_actuators(actuator, i)
        
        # Add sensors
        sensor = ET.SubElement(root, "sensor")
        for i in range(num_drones):
            self._add_drone_sensors(sensor, i)
        
        # Add keyframes
        keyframe = ET.SubElement(root, "keyframe")
        self._add_hover_keyframe(keyframe, num_drones, positions)
        
        # Write to file
        self._write_xml_file(root, output_file)
        print(f"Generated MuJoCo XML with {num_drones} drones: {output_file}")
        
        return output_file
    
    def _add_default_classes(self, root):
        """Add default class definitions"""
        default = ET.SubElement(root, "default")
        
        x2_default = ET.SubElement(default, "default")
        x2_default.set("class", "x2")
        
        geom = ET.SubElement(x2_default, "geom")
        geom.set("mass", "0")
        
        motor = ET.SubElement(x2_default, "motor")
        motor.set("ctrlrange", "0 13")
        
        mesh = ET.SubElement(x2_default, "mesh")
        mesh.set("scale", "0.01 0.01 0.01")
        
        # Visual default
        visual_default = ET.SubElement(x2_default, "default")
        visual_default.set("class", "visual")
        visual_geom = ET.SubElement(visual_default, "geom")
        visual_geom.set("group", "2")
        visual_geom.set("type", "mesh")
        visual_geom.set("contype", "0")
        visual_geom.set("conaffinity", "0")
        
        # Collision default
        collision_default = ET.SubElement(x2_default, "default")
        collision_default.set("class", "collision")
        collision_geom = ET.SubElement(collision_default, "geom")
        collision_geom.set("group", "3")
        collision_geom.set("type", "box")
        
        # Rotor default
        rotor_default = ET.SubElement(collision_default, "default")
        rotor_default.set("class", "rotor")
        rotor_geom = ET.SubElement(rotor_default, "geom")
        rotor_geom.set("type", "ellipsoid")
        rotor_geom.set("size", ".13 .13 .01")
        
        site = ET.SubElement(x2_default, "site")
        site.set("group", "5")
    
    def _add_assets(self, root):
        """Add asset definitions"""
        asset = ET.SubElement(root, "asset")
        
        # Skybox texture
        skybox = ET.SubElement(asset, "texture")
        skybox.set("type", "skybox")
        skybox.set("builtin", "gradient")
        skybox.set("rgb1", "0.3 0.5 0.7")
        skybox.set("rgb2", "0 0 0")
        skybox.set("width", "512")
        skybox.set("height", "3072")
        
        # Ground texture
        ground_tex = ET.SubElement(asset, "texture")
        ground_tex.set("type", "2d")
        ground_tex.set("name", "groundplane")
        ground_tex.set("builtin", "checker")
        ground_tex.set("mark", "edge")
        ground_tex.set("rgb1", "0.2 0.3 0.4")
        ground_tex.set("rgb2", "0.1 0.2 0.3")
        ground_tex.set("markrgb", "0.8 0.8 0.8")
        ground_tex.set("width", "300")
        ground_tex.set("height", "300")
        
        # Drone texture
        drone_tex = ET.SubElement(asset, "texture")
        drone_tex.set("type", "2d")
        drone_tex.set("file", "X2_lowpoly_texture_SpinningProps_1024.png")
        
        # Materials
        ground_mat = ET.SubElement(asset, "material")
        ground_mat.set("name", "groundplane")
        ground_mat.set("texture", "groundplane")
        ground_mat.set("texuniform", "true")
        ground_mat.set("texrepeat", "5 5")
        ground_mat.set("reflectance", "0.2")
        
        drone_mat = ET.SubElement(asset, "material")
        drone_mat.set("name", "phong3SG")
        drone_mat.set("texture", "X2_lowpoly_texture_SpinningProps_1024")
        
        invisible_mat = ET.SubElement(asset, "material")
        invisible_mat.set("name", "invisible")
        invisible_mat.set("rgba", "0 0 0 0")
        
        # Mesh
        mesh = ET.SubElement(asset, "mesh")
        mesh.set("class", "x2")
        mesh.set("file", "X2_lowpoly.obj")
    
    def _generate_positions(self, num_drones, formation, spacing):
        """Generate drone positions based on formation type"""
        positions = []
        
        if formation == "grid":
            grid_size = math.ceil(math.sqrt(num_drones))
            for i in range(num_drones):
                row = i // grid_size
                col = i % grid_size
                x = (col - grid_size/2 + 0.5) * spacing
                y = (row - grid_size/2 + 0.5) * spacing
                z = 0.1
                positions.append((x, y, z))
                
        elif formation == "circle":
            radius = num_drones * spacing / (2 * math.pi)
            for i in range(num_drones):
                angle = 2 * math.pi * i / num_drones
                x = radius * math.cos(angle)
                y = radius * math.sin(angle)
                z = 0.1
                positions.append((x, y, z))
                
        elif formation == "line":
            for i in range(num_drones):
                x = (i - num_drones/2 + 0.5) * spacing
                y = 0
                z = 0.1
                positions.append((x, y, z))
                
        elif formation == "random":
            import random
            area_size = math.sqrt(num_drones) * spacing
            for i in range(num_drones):
                x = random.uniform(-area_size/2, area_size/2)
                y = random.uniform(-area_size/2, area_size/2)
                z = random.uniform(0.1, 0.5)
                positions.append((x, y, z))
                
        return positions
    
    def _add_drone(self, worldbody, drone_id, position):
        """Add a single drone to the worldbody"""
        x, y, z = position
        
        # Spotlight for each drone
        spotlight = ET.SubElement(worldbody, "light")
        spotlight.set("name", f"spotlight_{drone_id}")
        spotlight.set("mode", "targetbodycom")
        spotlight.set("target", f"x2_{drone_id}")
        spotlight.set("pos", f"{x} {y-1} {z+2}")
        
        # Drone body
        body = ET.SubElement(worldbody, "body")
        body.set("name", f"x2_{drone_id}")
        body.set("pos", f"{x} {y} {z}")
        body.set("childclass", "x2")
        
        # Free joint
        freejoint = ET.SubElement(body, "freejoint")
        
        # Camera
        camera = ET.SubElement(body, "camera")
        camera.set("name", f"track_{drone_id}")
        camera.set("pos", "0 0 0")
        camera.set("xyaxes", "1 0 0 0 1 0")
        
        # IMU site
        imu_site = ET.SubElement(body, "site")
        imu_site.set("name", f"imu_{drone_id}")
        imu_site.set("pos", "0 0 .02")
        
        # Visual geometry
        visual_geom = ET.SubElement(body, "geom")
        visual_geom.set("material", "phong3SG")
        visual_geom.set("mesh", "X2_lowpoly")
        visual_geom.set("class", "visual")
        visual_geom.set("quat", "0 0 1 1")
        
        # Collision geometries
        collision_geoms = [
            (".06 .027 .02", ".04 0 .02"),
            (".06 .027 .02", ".04 0 .06"),
            (".05 .027 .02", "-.07 0 .065"),
            (".023 .017 .01", "-.137 .008 .065", "1 0 0 1")
        ]
        
        for i, geom_data in enumerate(collision_geoms):
            geom = ET.SubElement(body, "geom")
            geom.set("class", "collision")
            geom.set("size", geom_data[0])
            geom.set("pos", geom_data[1])
            if len(geom_data) > 2:
                geom.set("quat", geom_data[2])
        
        # Rotors
        rotor_positions = [
            ("-.14 -.18 .05", f"rotor1_{drone_id}"),
            ("-.14 .18 .05", f"rotor2_{drone_id}"),
            (".14 .18 .08", f"rotor3_{drone_id}"),
            (".14 -.18 .08", f"rotor4_{drone_id}")
        ]
        
        for pos, name in rotor_positions:
            rotor = ET.SubElement(body, "geom")
            rotor.set("name", name)
            rotor.set("class", "rotor")
            rotor.set("pos", pos)
            rotor.set("mass", ".25")
        
        # Central mass
        central_mass = ET.SubElement(body, "geom")
        central_mass.set("size", ".16 .04 .02")
        central_mass.set("pos", "0 0 0.02")
        central_mass.set("type", "ellipsoid")
        central_mass.set("mass", ".325")
        central_mass.set("class", "visual")
        central_mass.set("material", "invisible")
        
        # Thrust sites
        thrust_positions = [
            ("-.14 -.18 .05", f"thrust1_{drone_id}"),
            ("-.14 .18 .05", f"thrust2_{drone_id}"),
            (".14 .18 .08", f"thrust3_{drone_id}"),
            (".14 -.18 .08", f"thrust4_{drone_id}")
        ]
        
        for pos, name in thrust_positions:
            site = ET.SubElement(body, "site")
            site.set("name", name)
            site.set("pos", pos)
    
    def _add_drone_actuators(self, actuator, drone_id):
        """Add actuators for a single drone"""
        motor_configs = [
            (f"thrust1_{drone_id}", "0 0 1 0 0 -.0201"),
            (f"thrust2_{drone_id}", "0 0 1 0 0 .0201"),
            (f"thrust3_{drone_id}", "0 0 1 0 0 .0201"),
            (f"thrust4_{drone_id}", "0 0 1 0 0 -.0201")
        ]
        
        for site_name, gear in motor_configs:
            motor = ET.SubElement(actuator, "motor")
            motor.set("class", "x2")
            motor.set("name", site_name.replace("thrust", "motor"))
            motor.set("site", site_name)
            motor.set("gear", gear)
    
    def _add_drone_sensors(self, sensor, drone_id):
        """Add sensors for a single drone"""
        # Gyroscope
        gyro = ET.SubElement(sensor, "gyro")
        gyro.set("name", f"body_gyro_{drone_id}")
        gyro.set("site", f"imu_{drone_id}")
        
        # Accelerometer
        accel = ET.SubElement(sensor, "accelerometer")
        accel.set("name", f"body_linacc_{drone_id}")
        accel.set("site", f"imu_{drone_id}")
        
        # Frame quaternion
        framequat = ET.SubElement(sensor, "framequat")
        framequat.set("name", f"body_quat_{drone_id}")
        framequat.set("objtype", "site")
        framequat.set("objname", f"imu_{drone_id}")
    
    def _add_hover_keyframe(self, keyframe, num_drones, positions):
        """Add hover keyframe for all drones"""
        # Build qpos string (7 values per drone: x, y, z, qw, qx, qy, qz)
        qpos_values = []
        for pos in positions:
            x, y, z = pos
            qpos_values.extend([str(x), str(y), str(z+0.2), "1", "0", "0", "0"])
        
        # Build ctrl string (4 thrust values per drone)
        ctrl_values = [str(self.hover_thrust)] * (4 * num_drones)
        
        key = ET.SubElement(keyframe, "key")
        key.set("name", "hover")
        key.set("qpos", " ".join(qpos_values))
        key.set("ctrl", " ".join(ctrl_values))
    
    def _write_xml_file(self, root, filename):
        """Write XML tree to file with proper formatting"""
        rough_string = ET.tostring(root, 'unicode')
        reparsed = minidom.parseString(rough_string)

        assets_dir = os.path.join(os.path.dirname(__file__), 'assets')
        os.makedirs(assets_dir, exist_ok=True)  # ✅ Create directory if it doesn't exist

        full_path = os.path.join(assets_dir, filename)
        with open(full_path, 'w') as f:
            f.write(reparsed.toprettyxml(indent="  "))


def main():
    generator = MuJoCoMultiDroneGenerator()
    # Interactive mode
    print("\n--- Interactive Mode ---")
    try:
        num = int(input("Enter number of drones: "))
        formation = input("Enter formation (grid/circle/line/random): ").lower()
        spacing = float(input("Enter spacing between drones: "))
        filename = input("Enter output filename (e.g., my_scene.xml): ")
        
        if formation not in ["grid", "circle", "line", "random"]:
            formation = "grid"
            print("Invalid formation, using 'grid'")
        
        generator.create_multi_drone_xml(num, formation, spacing, filename)
        print(f"\nSuccessfully created {filename} with {num} drones!")
        
    except (ValueError, KeyboardInterrupt):
        print("Interactive mode cancelled or invalid input.")


# Example usage
if __name__ == "__main__":
    main()