from roboticstoolbox import Robot
from .utilities import Motion_Visualization, conversions
try:
    import matplotlib
    matplotlib.rcdefaults()
except:
    pass
from pathlib import Path
basepath = Path(__file__).parent

try:
    # roboticstoolbox >= 1.4: a module function returning (links, name, path);
    # Robot.__init__ no longer takes urdf_string/urdf_filepath. Relative mesh
    # paths resolve against the URDF file's folder.
    from roboticstoolbox.models.URDF.URDFRobot import URDF_read as _urdf_read_new
except ImportError:
    _urdf_read_new = None


def _read_urdf(robot, filename):
    """Links, name and the extra Robot.__init__ kwargs, for old and new RTB."""
    path = basepath.joinpath(filename)
    if _urdf_read_new is not None:
        links, name, _ = _urdf_read_new(path)
        return links, name, {}
    links, name, urdf_string, urdf_filepath = robot.URDF_read(
        path, tld=basepath.as_posix())
    return links, name, {"urdf_string": urdf_string,
                         "urdf_filepath": urdf_filepath}

@conversions
class Tx200_Ceiling(Robot):
    def __init__(
        self,
        vis=None,
        jf_id = None,
        ):
        if "07" in jf_id:
            jf_id = "_16M"
        else:
            jf_id = ""
        links, name, kwargs = _read_urdf(self, f"tx200_ceiling{jf_id}.urdf")
        kwargs.pop("urdf_filepath", None)

        super().__init__(
            links,
            name=name,
            manufacturer="Staeubli",
            **kwargs,
            )

        self.sim = Motion_Visualization(
            vis = vis,
            robot = self,
            camera_views = [
                [[-3.000,0,1.500], [0,0,1.500]],
            ],
            links = self.links
            )

@conversions
class GPS(Robot):
    def __init__(
        self,
        vis=None,
        ):
        links, name, kwargs = _read_urdf(self, "gps_phi_stage_hex.urdf")
        kwargs.pop("urdf_filepath", None)

        super().__init__(
            links,
            name=name,
            manufacturer="Huber",
            **kwargs,
            )

        self.sim = Motion_Visualization(
            vis = vis,
            robot = self,
            camera_views = [
                [[-3.000,0,1.500], [0,0,1.500]],
            ],
            links = self.links
            )


@conversions
class Tx200_Floor(Robot):
    def __init__(
            self,
            vis=None,
            ):
        links, name, kwargs = _read_urdf(self, "tx200_floor.urdf")

        super().__init__(
            links,
            name=name,
            manufacturer="Staeubli",
            **kwargs,
            )
        self.sim = Motion_Visualization(
            vis = vis,
            robot = self,
            )
