"""
| File: monocular_camera.py
| Author: Marcelo Jacinto (marcelo.jacinto@tecnico.ulisboa.pt)
| License: BSD-3-Clause. Copyright (c) 2024, Marcelo Jacinto. All rights reserved.
| Description: Simulates a monocular camera attached to the vehicle
"""
__all__ = ["MonocularCamera"]

from pegasus.simulator.logic.state import State
from pegasus.simulator.logic.graphical_sensors import GraphicalSensor
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface

# Isaac Sim 6.0: the isaacsim.sensors.camera.Camera class was removed. Cameras are now
# created as standard USD Camera prims and the image stream is obtained through a
# replicator render product attached to that prim.
import omni.replicator.core as rep
from pxr import UsdGeom, Gf
from omni.usd import get_stage_next_free_path

# Auxiliary scipy and numpy modules
import numpy as np
from scipy.spatial.transform import Rotation


class MonocularCamera(GraphicalSensor):
    """
    The class that implements a monocular camera sensor. This class inherits the base class GraphicalSensor.
    """

    def __init__(self, camera_name, config={}):
        """
        Initialize the MonocularCamera class
        
        Check the oficial documentation for the Camera class in Isaac Sim: 
        https://docs.omniverse.nvidia.com/isaacsim/latest/features/sensors_simulation/isaac_sim_sensors_camera.html#isaac-sim-sensors-camera

        Args:
            config (dict): A Dictionary that contains all the parameters for configuring the MonocularCamera - it can be empty or only have some of the parameters used by the MonocularCamera.

        Examples:
            The dictionary default parameters are

            >>> {"depth": True,
            >>> "position": np.array([0.30, 0.0, 0.0]),
            >>> "orientation": np.array([0.0, 0.0, 0.0]),
            >>> "resolution": (1920, 1200),
            >>> "clipping_range": (0.05, 100.0),
            >>> "frequency": 30,
            >>> "intrinsics": None),
            >>> "distortion_coefficients": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])}
        """

        # Initialize the Super class "object" attributes
        super().__init__(sensor_type="MonocularCamera", update_rate=config.get("frequency", 30.0))        
        
        # Setup the name of the camera primitive path
        self._camera_name = camera_name
        self._stage_prim_path = ""

        # Configurations of the camera
        self._depth = config.get("depth", True)
        self._position = config.get("position", np.array([0.30, 0.0, 0.0]))
        self._orientation = config.get("orientation", np.array([-90.0, 0.0, 90.0]))
        self._resolution = config.get("resolution", (1920, 1200))
        self._clipping_range = config.get("clipping_range", (0.05, 100.0))
        self._frequency = config.get("frequency", 30)
        self._intrinsics = config.get("intrinsics", None)
        self._distortion_coefficients = config.get("distortion_coefficients", None)

        # Set the values for the intrinsics if provided
        if self._intrinsics is not None:
            # Set the camera intrinsics
            ((self.fx,_,self.cx),(_,self.fy,self.cy),(_,_,_)) = self._intrinsics
        else:
            # Assume a default field of view of 70 degrees
            self.fov = 70.0  # degrees
            self.fx = 0.5 * self._resolution[0] / np.tan(0.5 * np.radians(self.fov))
            self.fy = self.fx
            self.cx = 0.5 * self._resolution[0]
            self.cy = 0.5 * self._resolution[1]

        self._intrinsics = np.array([[self.fx, 0.0, self.cx],
                                     [0.0, self.fy, self.cy],
                                     [0.0, 0.0, 1.0]])

        # Setup an empty camera output dictionary
        self._state = {}
        self._camera_full_set = False

        # USD camera prim and the replicator render product attached to it (Isaac Sim 6.0)
        self._camera_prim = None
        self._render_product = None
        self._render_product_path = None

        self.counter = 0


    def initialize(self, vehicle):

        # Initialize the Super class "object" attributes
        super().initialize(vehicle)

        # Get the complete stage prefix for the camera
        self._stage_prim_path = get_stage_next_free_path(PegasusInterface().world.stage, self._vehicle.prim_path + "/body/" + self._camera_name, False)

        # Get the camera name that was actually created (and update the camera name)
        self._camera_name = self._stage_prim_path.rpartition("/")[-1]

        # Create a standard USD Camera prim attached to the rigid body vehicle
        stage = PegasusInterface().world.stage
        self._camera_prim = stage.DefinePrim(self._stage_prim_path, "Camera")

        # Set the camera position/orientation locally with respect to the drone using USD xform ops
        xformable = UsdGeom.Xformable(self._camera_prim)
        xformable.ClearXformOpOrder()
        xformable.AddTranslateOp().Set(Gf.Vec3d(float(self._position[0]), float(self._position[1]), float(self._position[2])))
        orient_quat = Rotation.from_euler("ZYX", self._orientation, degrees=True).as_quat()  # [x, y, z, w]
        xformable.AddOrientOp().Set(Gf.Quatf(float(orient_quat[3]), float(orient_quat[0]), float(orient_quat[1]), float(orient_quat[2])))

        # Encode the requested intrinsics (fx, fy, cx, cy) into the USD camera attributes, so that
        # the rendered image is consistent with the camera_info that gets published.
        cam = UsdGeom.Camera(self._camera_prim)
        h_aperture = float(self._resolution[0])
        v_aperture = self.fx * float(self._resolution[1]) / self.fy
        cam.GetFocalLengthAttr().Set(float(self.fx))
        cam.GetHorizontalApertureAttr().Set(h_aperture)
        cam.GetVerticalApertureAttr().Set(float(v_aperture))
        cam.GetHorizontalApertureOffsetAttr().Set(float(self.cx - 0.5 * self._resolution[0]))
        cam.GetVerticalApertureOffsetAttr().Set(float(self.cy - 0.5 * self._resolution[1]))
        cam.GetClippingRangeAttr().Set(Gf.Vec2f(float(self._clipping_range[0]), float(self._clipping_range[1])))

    def start(self):

        # Create the replicator render product for the camera. This is what produces the image
        # stream that the ROS2 (or other) backends publish.
        self._render_product = rep.create.render_product(self._stage_prim_path, self._resolution)
        self._render_product_path = self._render_product.path

        # Signal that the camera is fully set
        self._camera_full_set = True

    def stop(self):
        self._camera_full_set = False

        # Destroy the render product so it can be recreated cleanly on the next play
        if self._render_product is not None:
            try:
                self._render_product.destroy()
            except Exception:
                pass
        self._render_product = None
        self._render_product_path = None

    @property
    def state(self):
        """
        (dict) The 'state' of the sensor, i.e. the data produced by the sensor at any given point in time
        """
        return self._state


    @GraphicalSensor.update_at_rate
    def update(self, state: State, dt: float):
        """Method that gets the current RGB image from the camera and returns it as a dictionary.

        Args:
            state (State): The current state of the vehicle.
            dt (float): The time elapsed between the previous and current function calls (s).

        Returns:
            (dict) A dictionary containing the current state of the sensor (the data produced by the sensor)
        """

        while self.counter < 100:
            self.counter += 1
            return

        # If all the camera properties are not set yet, return None
        if not self._camera_full_set:
            return None

        # Get the data from the camera
        try:
            self._state = {}
            self._state["camera_name"] = self._camera_name
            self._state["stage_prim_path"] = self._stage_prim_path
            self._state["render_product_path"] = self._render_product_path
            self._state["height"] = self._resolution[1]
            self._state["width"] = self._resolution[0]
            self._state["frequency"] = self._frequency
            self._state["intrinsics"] = self._intrinsics

            if self._depth:
                self._state["depth"] = True

            # The image data is streamed through the replicator render product
            # (self._render_product_path) and consumed by the backends (e.g. ROS2).

        # If something goes wrong during the data acquisition, just return None
        except:
            self._state = None

        return self._state
