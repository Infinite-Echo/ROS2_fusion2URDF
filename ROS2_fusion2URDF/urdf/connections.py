import adsk, adsk.core, adsk.fusion
import numpy as np
from .urdf_utils import get_occurrence_tf

class Connection:
    '''Connects two occurrences with an as-built joint, or rigidly if there is no joint (rigid group)'''
    def __init__(self, occ_one: adsk.fusion.Occurrence, occ_two: adsk.fusion.Occurrence, joint: adsk.fusion.AsBuiltJoint = None):
        self.occ_one = occ_one
        self.occ_two = occ_two
        self.joint = joint
        self.paths = (occ_one.fullPathName, occ_two.fullPathName)
        self.origin = None # Joint position in the root component (cm), only set if the joint is not rigid
        self.geometry_occ = None # Occurrence that the joint geometry was selected on

    def is_rigid(self) -> bool:
        return (self.joint == None) or (self.joint.jointMotion.jointType == adsk.fusion.JointTypes.RigidJointType)

    def get_child_occ(self, parent: adsk.fusion.Occurrence) -> adsk.fusion.Occurrence:
        if(parent.fullPathName == self.paths[0]):
            return self.occ_two
        else:
            return self.occ_one

    def get_axis(self, child: adsk.fusion.Occurrence) -> np.ndarray:
        '''Returns the joint axis in the child's local coordinates'''
        axis = np.array(self.joint.geometry.primaryAxisVector.asArray())
        # Fusion returns the axis in the local coordinates of the occurrence that the joint geometry was selected on
        if (self.geometry_occ == None) or (self.geometry_occ.fullPathName == child.fullPathName):
            return axis
        geometry_rotation = get_occurrence_tf(self.geometry_occ)[0:3, 0:3]
        child_rotation = get_occurrence_tf(child)[0:3, 0:3]
        return child_rotation.T @ geometry_rotation @ axis


class ConnectionFinder:
    def __init__(self, design: adsk.fusion.Design, app: adsk.core.Application):
        self._app = app
        self._root = design.rootComponent
        self.occurrences = {occ.fullPathName: occ for occ in self._root.allOccurrences}

    def get_connections(self) -> list[Connection]:
        joints = self._get_joint_connections()
        return joints + self._get_rigid_group_connections(joints)

    def _get_joint_connections(self) -> list[Connection]:
        connections = []
        for joint in self._root.allAsBuiltJoints:
            if joint.isSuppressed:
                continue
            occ_one = self._find_occurrence(joint.occurrenceOne, joint.assemblyContext)
            occ_two = self._find_occurrence(joint.occurrenceTwo, joint.assemblyContext)
            if (occ_one == None) or (occ_two == None):
                self._app.log(f'Warning: Joint "{joint.name}" Does Not Connect Two Components. Joint Will Be Ignored.')
                continue
            connection = Connection(occ_one, occ_two, joint)
            if not connection.is_rigid():
                self._set_geometry(connection)
            connections.append(connection)
        return connections

    def _set_geometry(self, connection: Connection):
        joint = connection.joint
        context = joint.assemblyContext
        try:
            connection.geometry_occ = self._find_occurrence(joint.geometry.entityOne.assemblyContext, context)
        except (AttributeError, RuntimeError):
            pass # Not all geometry belongs to an occurrence
        if connection.geometry_occ == None:
            self._app.log(f'Warning: Could Not Find Which Component The Geometry Of Joint "{joint.name}" Is On. Check Its Axis In The URDF.')

        origin = np.array(joint.geometry.origin.asArray())
        if context != None:
            # Fusion returns the origin in the coordinates of the original subassembly, so move it to where this copy is
            occ = connection.geometry_occ or connection.occ_one
            native_path = occ.fullPathName[len(context.fullPathName) + 1:]
            native_occ = next(o for o in context.component.allOccurrences if o.fullPathName == native_path)
            tf = np.dot(get_occurrence_tf(occ), np.linalg.inv(get_occurrence_tf(native_occ)))
            origin = np.dot(tf, np.append(origin, 1.0))[0:3]
        connection.origin = origin

    def _find_occurrence(self, occ: adsk.fusion.Occurrence, context: adsk.fusion.Occurrence) -> adsk.fusion.Occurrence:
        # Fusion leaves the subassembly out of the path when a joint is inside of it, so copies would look the same
        if occ == None:
            return None
        path = occ.fullPathName
        if (context != None) and not path.startswith(f'{context.fullPathName}+'):
            path = f'{context.fullPathName}+{path}'
        return self.occurrences.get(path)

    def _get_rigid_group_connections(self, joints: list[Connection]) -> list[Connection]:
        groups = self._get_rigid_groups(joints)
        # Joints come first, so a rigid group only connects components that are not already connected.
        # Each set in islands contains the paths of components that are connected to each other.
        islands = []
        for joint in joints:
            self._merge_islands(islands, joint.paths)

        connections = []
        for paths in groups:
            for path in paths[1:]:
                if self._merge_islands(islands, (paths[0], path)):
                    connections.append(Connection(self.occurrences[paths[0]], self.occurrences[path]))
        return connections

    def _merge_islands(self, islands: list[set], paths: tuple) -> bool:
        '''Returns False if the two paths were already connected'''
        if any(paths[0] in island and paths[1] in island for island in islands):
            return False
        touching = [island for island in islands if (paths[0] in island) or (paths[1] in island)]
        islands[:] = [island for island in islands if island not in touching]
        islands.append(set(paths).union(*touching))
        return True

    def _get_rigid_groups(self, joints: list[Connection]) -> list[list[str]]:
        groups = []
        for group in self._root.allRigidGroups:
            if group.isSuppressed:
                continue
            occs = [self._find_occurrence(occ, group.assemblyContext) for occ in group.occurrences]
            groups.append((group.name, [occ.fullPathName for occ in occs if occ != None]))

        used_paths = [path for joint in joints for path in joint.paths] + [path for _, paths in groups for path in paths]
        return [self._expand_subassemblies(name, paths, used_paths, joints) for name, paths in groups]

    def _expand_subassemblies(self, group_name: str, paths: list[str], used_paths: list[str], joints: list[Connection]) -> list[str]:
        '''Replaces a subassembly with the components inside of it if those are connected on their own'''
        expanded_paths = []
        for path in paths:
            prefix = f'{path}+'
            inner_paths = [used_path for used_path in used_paths if used_path.startswith(prefix)]
            if not inner_paths:
                expanded_paths.append(path)
            elif any(inner_path in paths for inner_path in inner_paths):
                continue # The group already lists the components it uses from this subassembly
            elif any(not joint.is_rigid() and all(p.startswith(prefix) for p in joint.paths) for joint in joints):
                self._app.log(f'Warning: Rigid Group "{group_name}" Contains "{path}" Which Has Moving Joints Inside. '
                              'It Will Be Ignored. Select The Component Inside Of It That Should Be Attached Instead.')
            else:
                expanded_paths.extend(inner_paths)
        return list(dict.fromkeys(expanded_paths))
