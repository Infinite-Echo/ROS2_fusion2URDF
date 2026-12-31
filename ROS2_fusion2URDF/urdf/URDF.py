from .link import Link
from .joint import Joint
from .connections import Connection, ConnectionFinder
from .urdf_utils import get_occurrence_tf, tf_to_rpy_str, tf_to_xyz_str, parse_occ_name, parse_name
from ..simulation.materials import Mats
from ..simulation.gazebo import GazeboXacro, GazeboReference, GazeboPlugin
from xml.etree.ElementTree import ElementTree, Element, SubElement
import xml.etree.ElementTree as ET
import xml.dom.minidom
import numpy as np
import adsk, adsk.core, adsk.fusion, traceback
import os, sys
from . import xacro as X

class URDF(ElementTree):
    def __init__(self, robot_name: str, export_path: str, app: adsk.core.Application, inputs: adsk.core.CommandInputs):
        super().__init__(
            element=Element(
                "robot",
                {"name": robot_name, "xmlns:xacro": "http://www.ros.org/wiki/xacro"},
            )
        )
        self.package_name = f'{robot_name}_description'
        self.robot_name = robot_name
        self.export_path = export_path
        self.app = app
        design = adsk.fusion.Design.cast(self.app.activeProduct)
        finder = ConnectionFinder(design=design, app=app)
        self._occurrences = finder.occurrences
        self._connections = finder.get_connections()
        self._init_names()
        self.invalid_inertia_components = []
        self._inputs = inputs
        self._material_table = adsk.core.TableCommandInput.cast(self._inputs.itemById('contact_coefficient_table'))
        self._materials = Mats(robot_name=robot_name, design=design, material_table=self._material_table, app=app)
        self._gazebo = GazeboXacro(robot_name=robot_name, design=design, app=app, cmd_inputs=inputs)
        self.stl_export_manager = design.exportManager
        self.getroot().append(X.Property('package_name', self.package_name))
        self.getroot().append(X.Include(f'$(find ${{package_name}})/src/urdf/materials.xacro'))
        self.getroot().append(X.Include(f'$(find ${{package_name}})/src/urdf/gazebo.xacro'))
        os.makedirs(f'{self.export_path}/{self.package_name}/src/meshes', exist_ok=True)

    def create_base_link(self, base_link_occ: adsk.fusion.Occurrence, base_footprint: adsk.fusion.ConstructionPoint = None):
        self._link_names[base_link_occ.fullPathName] = 'base'
        base_link = Link('base', app=self.app, cmd_inputs=self._inputs)
        # The base link's frame is already the component's frame, so the mesh and inertia need no offset or rotation
        base_link.set_inertial(base_link_occ)
        self.check_inertia(base_link, base_link_occ)
        base_link.visual.set_material(base_link_occ)
        self.add_material(base_link_occ)
        self.append_link(base_link)
        if base_footprint != None:
            self.create_base_footprint(base_link_occ, base_footprint)
        self.export_stl(base_link_occ)

    def create_base_footprint(self, base_link_occ: adsk.fusion.Occurrence, base_footprint: adsk.fusion.ConstructionPoint):
        base_footprint_link = Element('link', attrib={"name": f"base_footprint"})
        base_joint = Joint('base', None, cmd_inputs=self._inputs, app=self.app)
        base_joint.set_parent_value(parent_link='base_footprint', override_suffix=True)
        base_joint.set_child_value(child_link='base')

        base_link_tf = get_occurrence_tf(base_link_occ)
        base_footprint_tf = np.identity(4, dtype=np.float32)
        base_footprint_tf[0:3,3] = base_footprint.geometry.asArray()
        tf = np.dot(np.linalg.inv(base_footprint_tf), base_link_tf)
        base_joint.set_from_tf(tf=tf)
        self.append_link(base_footprint_link)
        self.append_joint(base_joint)
        return

    def traverse_link(self, parent_link: adsk.fusion.Occurrence, parent_connection: Connection = None):
        parent_path = parent_link.fullPathName

        for connection in self._connections:
            if parent_path in connection.paths:
                if connection is parent_connection:
                    continue
                child_link = connection.get_child_occ(parent=parent_link)
                if child_link.fullPathName in self._link_names:
                    raise RuntimeError(f'Joint "{connection.joint.name}" forms a loop between "{parent_path}" and "{child_link.fullPathName}". '
                                       'URDF does not support loops, so remove or suppress one of the joints in the loop.')
                self.create_link(child_link=child_link, connection=connection, parent_link=parent_link, parent_connection=parent_connection)
                self.traverse_link(parent_link=child_link, parent_connection=connection)

    def create_link(self, child_link: adsk.fusion.Occurrence, connection: Connection, parent_link: adsk.fusion.Occurrence, parent_connection: Connection = None):
        parent_link_tf = None
        child_link_tf = None
        child_joint_tf = None

        #create new link for child
        child_name = self._add_link_name(child_link)
        new_link = Link(child_name, app=self.app, cmd_inputs=self._inputs) # Initializes all xyz, rpy values to 0
        new_joint = Joint(self._add_joint_name(connection, parent_link, child_link), connection.joint, cmd_inputs=self._inputs, app=self.app)
        if not connection.is_rigid():
            new_joint.set_axis_value(connection.get_axis(child_link))
        new_joint.set_child_value(child_name)
        new_joint.set_parent_value(self._link_names[parent_link.fullPathName])
        
        '''
        Important Notes:
            -Fusion API gives access to global coordinates of components; URDF uses local coordinates
            -If a joint is rigid, the joint origin uses the child link's origin because rigid-asBuiltJoints do not have a geometry property. 
             In this case, the child link's offsets are set to zero inside the visual, collision, and inertial properties in the URDF
            -Rigid groups are exported the same way as rigid joints
            -If a joint is not rigid, the child link's properties must be offset because the joint's geometry origin is used instead of the child link's origin
                -Additionally, when a new joint references a link whose parent joint is non-rigid, the new joint's origin starts from the parent's joint origin, not the link's origin
        '''

        if(parent_connection != None) and (not parent_connection.is_rigid()):
            parent_link_tf = get_occurrence_tf(parent_link)
            parent_joint_xyz = parent_connection.origin
            parent_link_tf[0:3, 3] = parent_joint_xyz
        else:
            parent_link_tf = get_occurrence_tf(parent_link)
            
        child_link_tf = get_occurrence_tf(child_link)
        if(not connection.is_rigid()):
            tf = get_occurrence_tf(child_link)
            child_joint_xyz = connection.origin
            tf[0:3, 3] = child_joint_xyz
            child_joint_tf = np.dot(np.linalg.inv(parent_link_tf), tf)
            new_link.set_xyz(tf_to_xyz_str(np.dot(np.linalg.inv(tf), child_link_tf))) # Set offsets in link since joint is non-rigid
        else:
            child_joint_tf = np.dot(np.linalg.inv(parent_link_tf), child_link_tf)

        new_joint.set_from_tf(child_joint_tf)
        new_link.set_inertial(child_link)
        self.check_inertia(new_link, child_link)
        new_link.set_materials(child_link)
        self.add_material(child_link)
        self.append_link(new_link)
        self.append_joint(new_joint)
        self.export_stl(child_link)
        return

    def check_inertia(self, link: Link, occ: adsk.fusion.Occurrence):
        if not link.has_valid_inertia(occ):
            self.invalid_inertia_components.append(occ.fullPathName)

    def add_material(self, occ: adsk.fusion.Occurrence):
        material = occ.component.material
        if material == None:
            self.app.log(f'Warning: Component "{occ.fullPathName}" Has No Material. No Color Will Be Exported For It.')
            return
        self._materials.add_new_material(material)

    def get_missing_components(self) -> list[str]:
        '''Returns visible components with bodies that are not connected to the base link'''
        missing_components = []
        for path, occ in self._occurrences.items():
            is_exported = any(path == link_path or path.startswith(f'{link_path}+') for link_path in self._link_names)
            if (not is_exported) and occ.isVisible and (occ.component.bRepBodies.count > 0):
                missing_components.append(path)
        return missing_components

    def append_link(self, link: Element):
        self.getroot().append(link)

    def append_joint(self, joint: Element):
        self.getroot().append(joint)

    def export_stl(self, occ: adsk.fusion.Occurrence):
        link_name = self._link_names[occ.fullPathName]
        stl_options = self.stl_export_manager.createSTLExportOptions(occ)
        stl_options.filename = f'{self.export_path}/{self.package_name}/src/meshes/{link_name}.stl'
        self.stl_export_manager.execute(stl_options)
        del(stl_options)

        # export collision meshes if low refinement used
        if(self._inputs.itemById('collision_mesh_refinement_input').value):
            stl_options = self.stl_export_manager.createSTLExportOptions(occ)
            stl_options.filename = f'{self.export_path}/{self.package_name}/src/meshes/{link_name}_collision.stl'
            stl_options.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementLow
            self.stl_export_manager.execute(stl_options)
            del(stl_options)

    def export(self):
        os.makedirs(f'{self.export_path}/{self.package_name}/src/urdf', exist_ok=True)
        self.write_xml_to_file(self.getroot(), f'{self.export_path}/{self.package_name}/src/urdf/{self.robot_name}.xacro')
        self.write_xml_to_file(self._materials.getroot(), f'{self.export_path}/{self.package_name}/src/urdf/materials.xacro')
        self.write_xml_to_file(self._gazebo.getroot(), f'{self.export_path}/{self.package_name}/src/urdf/gazebo.xacro')
        
    def write_xml_to_file(self, root_element: Element, filepath: str):
        xml_string = ET.tostring(root_element, 'utf-8')
        formatted_xml = self.prettify_urdf(xml_string=xml_string)
        with open(filepath, 'w') as file:
            file.write(formatted_xml)

    def prettify_urdf(self, xml_string):
        """Return a pretty-printed XML string for the given URDF."""
        dom = xml.dom.minidom.parseString(xml_string)
        pretty_xml = dom.toprettyxml(indent="  ")

        # Add new lines between <link> and <joint> elements for better readability
        lines = pretty_xml.split('\n')
        new_lines = []
        for line in lines:
            if (line.strip() == '</link>') or (line.strip() == '</joint>') or (line.strip().startswith('</xacro')):
                new_lines.append(f'{line}\n')
            else:
                new_lines.append(line)
        
        return '\n'.join(new_lines)
    
    def _init_names(self):
        # Links are looked up by fullPathName because occurrence names can repeat in different subassemblies
        self._link_names = {}
        # 'base' is always used by the base link and the base_footprint joint
        self._used_link_names = {'base'}
        self._used_joint_names = {'base'}
        # Original names are reserved so that a numbered copy never takes the name of another component or joint
        self._reserved_link_names = set()
        self._reserved_joint_names = set()
        for connection in self._connections:
            self._reserved_link_names.add(parse_occ_name(connection.occ_one).lower())
            self._reserved_link_names.add(parse_occ_name(connection.occ_two).lower())
            if connection.joint != None:
                self._reserved_joint_names.add(parse_name(connection.joint.name).lower())

    def _add_link_name(self, occ: adsk.fusion.Occurrence) -> str:
        name = self._create_unique_name(parse_occ_name(occ), self._used_link_names, self._reserved_link_names)
        self._link_names[occ.fullPathName] = name
        if name != parse_occ_name(occ):
            self.app.log(f'Component "{occ.fullPathName}" Exported As "{name}"')
        return name

    def _add_joint_name(self, connection: Connection, parent_link: adsk.fusion.Occurrence, child_link: adsk.fusion.Occurrence) -> str:
        if connection.joint != None:
            name = parse_name(connection.joint.name)
        else: # Rigid groups have no joint name
            name = f'{self._link_names[parent_link.fullPathName]}_to_{self._link_names[child_link.fullPathName]}'
        return self._create_unique_name(name, self._used_joint_names, self._reserved_joint_names)

    def _create_unique_name(self, name: str, used_names: set[str], reserved_names: set[str]) -> str:
        # Names are compared in lowercase because mesh filenames are not case sensitive on Windows and macOS
        unique_name = name
        count = 1
        while (unique_name.lower() in used_names) or (count > 1 and unique_name.lower() in reserved_names):
            count += 1
            unique_name = f'{name}_{count}'
        used_names.add(unique_name.lower())
        return unique_name

    def get_input_value(self, input_name: str):
        pass
