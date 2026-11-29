"""Contact wrench inputs, reference-frame transformations and robot kinematics.

URDF parsing stays here; the whole-robot FK, CoG-relative point pose and the
finite-difference contact Jacobian run in retarget._kernel.ContactTree.
"""
import xml.etree.ElementTree as ET
from collections import deque

import numpy as np

from . import _kernel
from .shape import transform, vector

KINDS = {"fixed": 0, "revolute": 1, "continuous": 1, "prismatic": 2}


def origin(element):
    if element is None:
        return np.eye(4)
    xyz = [float(v) for v in element.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in element.get("rpy", "0 0 0").split()]
    return transform(xyz, rpy)


def anchor_position(reference, world_rotation, relative_point):
    """Thesis eq:anchor-compensation / eq:bimanual-center-position.

    The same command q_cmd used for the joints must produce relative_point.
    This fixes the point's position; it does not command a fixed orientation.
    """
    reference, relative_point = (np.asarray(v, dtype=float) for v in (reference, relative_point))
    world_rotation = np.asarray(world_rotation, dtype=float)
    if (reference.shape != (3,) or relative_point.shape != (3,) or world_rotation.shape != (3, 3)
            or not all(np.all(np.isfinite(v)) for v in (reference, relative_point, world_rotation))
            or not np.allclose(world_rotation.T @ world_rotation, np.eye(3), atol=1e-7)
            or not np.isclose(np.linalg.det(world_rotation), 1., atol=1e-7)):
        raise ValueError("invalid anchor position or rotation")
    return reference - world_rotation @ relative_point


class ContactModel:
    def __init__(self, xml, fc="fc", tip="link1"):
        root = ET.fromstring(xml)
        self.fc, self.tip = fc, tip
        self.masses, self.joints = [], []
        links = {e.get("name") for e in root.findall("link")}
        children = set()
        for e in root.findall("link"):
            inertial = e.find("inertial")
            if inertial is not None:
                mass = float(inertial.find("mass").get("value"))
                self.masses.append((e.get("name"), mass, origin(inertial.find("origin"))[:3, 3]))
        for e in root.findall("joint"):
            kind = e.get("type")
            if kind not in ("fixed", "revolute", "continuous", "prismatic") or e.find("mimic") is not None:
                raise ValueError("unsupported joint: " + e.get("name"))
            axis = e.find("axis")
            axis = np.fromstring(axis.get("xyz", "1 0 0") if axis is not None else "1 0 0", sep=" ")
            parent, child = e.find("parent").get("link"), e.find("child").get("link")
            self.joints.append((e.get("name"), kind, parent, child, origin(e.find("origin")), axis))
            children.add(child)
        roots = links - children
        if len(roots) != 1 or fc not in links or tip not in links or sum(m for _, m, _ in self.masses) <= 0:
            raise ValueError("invalid URDF roots, mass, FC or tip")
        self.root = roots.pop()
        self.required_joints = {name for name, kind, _, _, _, _ in self.joints
                                if kind != "fixed" and not name.startswith("rotor")}
        # Native tree: links by index, movable joints by position-vector index,
        # joints in topological order from the root.
        self.links = sorted(links)
        self.link_index = {name: i for i, name in enumerate(self.links)}
        self.movable = [name for name, kind, _, _, _, _ in self.joints if kind != "fixed"]
        self.movable_index = {name: i for i, name in enumerate(self.movable)}
        by_parent = {}
        for joint in self.joints:
            by_parent.setdefault(joint[2], []).append(joint)
        ordered, queue = [], deque([self.root])
        while queue:
            for name, kind, parent, child, offset, axis in by_parent.get(queue.popleft(), []):
                if kind in ("revolute", "continuous") and np.linalg.norm(axis) < 1e-12:
                    raise ValueError("invalid axis or angle")
                ordered.append((self.link_index[parent], self.link_index[child], KINDS[kind],
                                self.movable_index.get(name, -1), offset, axis))
                queue.append(child)
        if len(ordered) != len(self.joints):
            raise ValueError("disconnected URDF")
        masses = [(self.link_index[name], m, p) for name, m, p in self.masses]
        self.native = _kernel.ContactTree(len(self.links), self.link_index[fc], ordered, masses, len(self.movable))

    def positions(self, positions):
        """Movable joint vector; joints absent from the input are at zero."""
        return np.array([float(positions.get(name, 0.0)) for name in self.movable])

    def transforms(self, positions):
        frames = self.native.transforms(self.positions(positions))
        return dict(zip(self.links, frames))

    def point_pose(self, positions, link, point=(0., 0., 0.)):
        """Point pose relative to the CoG, expressed in the fixed FC orientation."""
        point = np.asarray(point, dtype=float)
        if point.shape != (3,) or not np.all(np.isfinite(point)):
            raise ValueError("point must contain three finite coordinates")
        return self.native.point_pose(self.positions(positions), self.link_index[link], point)

    def tip_pose(self, positions):
        return self.point_pose(positions, self.tip)

    def jacobian(self, positions, names, point=(0., 0., 0.), anchor=None, link=None):
        """Internal or anchored contact Jacobian, at one nominal configuration.

        Thesis eq:anchored-jacobian: fixed base orientation makes base
        compensation a pure translation, so subtract the anchor's linear
        Jacobian. The angular contact rows are unchanged.
        """
        missing = self.required_joints - positions.keys()
        if missing:
            raise ValueError("missing robot joints: " + ", ".join(sorted(missing)))
        link = self.tip if link is None else link
        absent = [name for name in names if name not in positions]
        if absent:
            raise KeyError(absent[0])
        point = np.asarray(point, dtype=float)
        if point.shape != (3,) or not np.all(np.isfinite(point)):
            raise ValueError("point must contain three finite coordinates")
        native_anchor = None
        if anchor is not None:
            native_anchor = (self.link_index[anchor['link']], vector(anchor['xyz'], 3))
        return self.native.jacobian(self.positions(positions), [self.movable_index[n] for n in names],
                                    self.link_index[link], point, native_anchor)

    def wrench_in_fc(self, positions, wrench, link=None):
        rotation_fc_tip = self.point_pose(positions,self.tip if link is None else link)[:3, :3]
        return np.r_[rotation_fc_tip @ wrench[:3], rotation_fc_tip @ wrench[3:]]


class ContactInputs:
    def __init__(self,specs,robot):
        if not isinstance(specs,list) or not specs:raise ValueError('at least one contact specification required')
        self.specs=[]
        self.robot=robot
        self.latest={}
        for spec in specs:
            link=spec.get('link','link1')
            if not isinstance(link,str) or not link:raise ValueError('contact link required')
            self.specs.append(dict(link=link,point=vector(spec.get('point',[0,0,0]),3).tolist(),
                                   topic=spec.get('topic','/'+robot+'/contact/wrench')))
        if len({s['topic'] for s in self.specs})!=len(self.specs):
            raise ValueError('each contact requires an individual wrench topic')

    def update(self,index,msg,received):
        self.latest[index]=(msg,received)

    def values(self,now,wall):
        contacts=[]
        for i,spec in enumerate(self.specs):
            if i not in self.latest:raise ValueError('contact wrench unavailable')
            msg,received=self.latest[i]
            stamp=msg.header.stamp.to_sec()
            if not stamp>0 or not 0<=now-stamp<=.25 or not 0<=wall-received<=.25:
                raise ValueError('contact wrench stale or future')
            frame=msg.header.frame_id.lstrip('/')
            local=frame in (spec['link'],self.robot+'/'+spec['link'])
            if not local and frame not in ('fc',self.robot+'/fc'):raise ValueError('contact frame mismatch')
            f,m=msg.wrench.force,msg.wrench.torque
            wrench=vector([f.x,f.y,f.z,m.x,m.y,m.z],6).tolist()
            contacts.append((spec['link'],spec['point'],wrench,local))
        return contacts
