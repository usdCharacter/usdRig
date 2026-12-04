#
# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the terms set forth in the LICENSE.txt file available
# in plugin/usdNoodles/ in this repository.
#

"""
USD Prim Authoring Utilities.

Provides utilities for creating and manipulating USD prims in the node graph,
particularly for node creation workflows.
"""

from pxr import Gf, Sdf, Tf

from ..intents import BACKDROP_POSITION_SCALE

try:
    from pxr import UsdUI
except ImportError:
    UsdUI = None


class PrimAuthor:
    """
    Utilities for creating prims in the USD stage.

    Provides methods for:
    - Generating unique prim names
    - Creating node prims (typed schema prims and Shaders)
    - Setting up default attributes and positions
    """

    @staticmethod
    def generate_unique_prim_name(stage, parent_path, base_name):
        """
        Generate a unique prim name like 'Xform1', 'Xform2', etc.

        Args:
            stage: The USD stage
            parent_path: Parent prim path (as Sdf.Path or string)
            base_name: Base name for the prim (e.g., "Xform", "Shader")

        Returns:
            str: Unique prim name (e.g., "Xform1", "Shader2")
        """
        # Ensure parent_path is a string
        if isinstance(parent_path, Sdf.Path):
            parent_path = str(parent_path)

        parent_prim = stage.GetPrimAtPath(parent_path)
        if not parent_prim or not parent_prim.IsValid():
            # If parent doesn't exist, start with 1
            return f"{base_name}1"

        # Find the highest numbered variant of this base name
        max_number = 0
        for child in parent_prim.GetAllChildren():
            child_name = child.GetName()
            if child_name.startswith(base_name):
                # Try to extract the number suffix
                suffix = child_name[len(base_name) :]
                if suffix.isdigit():
                    max_number = max(max_number, int(suffix))

        # Return the next number
        return f"{base_name}{max_number + 1}"

    @staticmethod
    def create_node_prim(stage, parent_path, prim_type, position, edit_target=None):
        """
        Create a new node prim in the USD stage.

        Uses Sdf to speed things up.

        Args:
            stage: The USD stage
            parent_path: Parent prim path (as Sdf.Path or string)
            prim_type: Schema type name of the prim to create (e.g., "Shader")
            position: World-space position (Gf.Vec2d)
            edit_target: Optional specific layer to author in (defaults to stage's edit target)

        Returns:
            Sdf.Path: Path to the created prim
        """
        if isinstance(parent_path, Sdf.Path):
            parent_path = str(parent_path)

        parent_prim = stage.GetPrimAtPath(parent_path)
        if not parent_prim or not parent_prim.IsValid():
            Tf.Warn(f"Cannot create prim: parent path {parent_path} does not exist")
            return None

        unique_name = PrimAuthor.generate_unique_prim_name(
            stage, parent_path, prim_type
        )
        if parent_path.endswith("/"):
            prim_path = f"{parent_path}{unique_name}"
        else:
            prim_path = f"{parent_path}/{unique_name}"

        prim_path = Sdf.Path(prim_path)

        target = edit_target or stage.GetEditTarget()
        layer = target.GetLayer()
        spec_path = target.MapToSpecPath(prim_path)
        if not spec_path:
            Tf.Warn(f"Cannot map {prim_path} into the edit target")
            return None

        if not layer:
            Tf.Warn("No edit target layer found")
            return None
        if layer.GetPrimAtPath(spec_path):
            Tf.Warn(f"A prim spec already exists at {spec_path}")
            return None

        try:
            primSpec = Sdf.CreatePrimInLayer(layer, spec_path)
            if not primSpec:
                Tf.Warn(f"Failed to create prim spec at {prim_path}")
                return None

            primSpec.typeName = prim_type
            primSpec.specifier = Sdf.SpecifierDef

            position_scale = 1.0 / 1000.0
            scaled_pos = Gf.Vec2f(
                position[0] * position_scale, position[1] * position_scale
            )

            attrSpec = Sdf.AttributeSpec(
                primSpec, "ui:nodegraph:node:pos", Sdf.ValueTypeNames.Float2
            )
            if attrSpec:
                attrSpec.default = scaled_pos

            Tf.Status(
                f"Created {prim_type} prim at {prim_path} with position {position}"
            )

            return prim_path

        except Exception as e:
            Tf.Warn(f"Error creating prim: {e}")
            import traceback

            traceback.print_exc()
            return None

    @staticmethod
    def create_from_spec(stage, parent_path, spec, position):
        """Author a node library's ``NodeSpec`` under *parent_path*.

        At the stage's edit target: a ``def`` prim spec of the spec's type,
        its attributes and ``ui:nodegraph:node:pos``, then any companion API
        schemas. Answers the new prim's path, or None (with a warning).
        """
        try:
            parent_path_str = str(parent_path)
            unique_name = PrimAuthor.generate_unique_prim_name(
                stage, parent_path_str, spec.base_name
            )

            if parent_path_str.endswith("/"):
                prim_path = Sdf.Path(f"{parent_path_str}{unique_name}")
            else:
                prim_path = Sdf.Path(f"{parent_path_str}/{unique_name}")

            target = stage.GetEditTarget()
            layer = target.GetLayer()
            spec_path = target.MapToSpecPath(prim_path)
            if not spec_path:
                Tf.Warn(f"Cannot map {prim_path} into the edit target")
                return None
            if not layer:
                Tf.Warn("No edit target layer found")
                return None

            prim_spec = Sdf.CreatePrimInLayer(layer, spec_path)
            if not prim_spec:
                Tf.Warn(f"Failed to create prim spec at {prim_path}")
                return None

            prim_spec.specifier = Sdf.SpecifierDef
            prim_spec.typeName = spec.type_name

            for attribute in spec.attributes:
                attr_spec = Sdf.AttributeSpec(
                    prim_spec,
                    attribute.name,
                    Sdf.ValueTypeNames.Find(attribute.type_name),
                )
                if attr_spec:
                    attr_spec.default = attribute.value

            position_scale = 1.0 / 1000.0
            scaled_pos = Gf.Vec2f(
                position[0] * position_scale, position[1] * position_scale
            )

            pos_attr_spec = Sdf.AttributeSpec(
                prim_spec, "ui:nodegraph:node:pos", Sdf.ValueTypeNames.Float2
            )
            if pos_attr_spec:
                pos_attr_spec.default = scaled_pos

            Tf.Status(spec.created.format(path=prim_path))

        except (Tf.ErrorException, RuntimeError, TypeError) as e:
            Tf.Warn(f"{spec.failure}: {e}")
            return None

        if spec.api_schemas:
            PrimAuthor.prepend_api_schemas_at_spec(
                stage, prim_path, spec.api_schemas, spec.defined_schemas
            )
        return prim_path

    @staticmethod
    def prepend_api_schemas_at_spec(stage, prim_path, names, defined=()):
        """Prepend the API schemas *names* lack at *prim_path*'s spec.

        From the spec, not the prim, so it is safe inside an
        ``Sdf.ChangeBlock`` where a new prim does not compose yet. Names in
        *defined* (applied by the type's definition) or already applied by
        the spec are skipped; an explicit list op is extended in place.
        """
        target = stage.GetEditTarget()
        spec = target.GetLayer().GetPrimAtPath(
            target.MapToSpecPath(Sdf.Path(prim_path))
        )
        if not spec:
            return
        try:
            current = spec.GetInfo("apiSchemas") or Sdf.TokenListOp()
            have = set(defined)
            have.update(current.GetAppliedItems())
            missing = [name for name in names if name not in have]
            if not missing:
                return
            merged = Sdf.TokenListOp()
            if current.isExplicit:
                merged.explicitItems = list(current.explicitItems) + missing
            else:
                for bucket in (
                    "addedItems",
                    "prependedItems",
                    "appendedItems",
                    "deletedItems",
                    "orderedItems",
                ):
                    setattr(merged, bucket, getattr(current, bucket))
                merged.prependedItems = list(merged.prependedItems) + missing
            spec.SetInfo("apiSchemas", merged)
        except (AttributeError, RuntimeError):
            pass

    BACKDROP_POSITION_SCALE = BACKDROP_POSITION_SCALE

    @staticmethod
    def author_backdrop(prim, name=None, position=None, size=None):
        """Author a backdrop's label, position and size at the edit target.

        Fields left as ``None`` are not touched. ``position`` and ``size``
        are graph-space values, scaled down by ``BACKDROP_POSITION_SCALE``
        like ``create_backdrop_prim``. Call it through the editor's
        ``EditSticker`` intent so the write is journaled and undoable.
        """
        if UsdUI is None:
            return
        if name is not None:
            backdrop = UsdUI.Backdrop(prim)
            descAttr = backdrop.GetDescriptionAttr()
            if not descAttr:
                descAttr = backdrop.CreateDescriptionAttr()
            if descAttr:
                descAttr.Set(name)
        scale = 1.0 / PrimAuthor.BACKDROP_POSITION_SCALE
        if position is not None:
            api = UsdUI.NodeGraphNodeAPI(prim)
            posAttr = api.GetPosAttr()
            if not posAttr:
                posAttr = api.CreatePosAttr()
            if posAttr:
                posAttr.Set(Gf.Vec2f(position[0] * scale, position[1] * scale))
        if size is not None:
            api = UsdUI.NodeGraphNodeAPI(prim)
            sizeAttr = api.GetSizeAttr()
            if not sizeAttr:
                sizeAttr = api.CreateSizeAttr()
            if sizeAttr:
                sizeAttr.Set(Gf.Vec2f(size[0] * scale, size[1] * scale))

    @staticmethod
    def create_backdrop_prim(
        stage,
        parent_path,
        position,
        size,
        description="",
        color=None,
        edit_target=None,
    ):
        """Create a new Backdrop prim in the USD stage.

        Args:
            stage: The USD stage
            parent_path: Parent prim path (as Sdf.Path or string)
            position: World-space position (Gf.Vec2d)
            size: World-space size (Gf.Vec2d)
            description: Text label for the backdrop
            color: Optional display color as Gf.Vec3f (0-1 range)
            edit_target: Optional specific layer to author in

        Returns:
            Sdf.Path: Path to the created prim, or None on failure
        """
        if isinstance(parent_path, Sdf.Path):
            parent_path = str(parent_path)

        parent_prim = stage.GetPrimAtPath(parent_path)
        if not parent_prim or not parent_prim.IsValid():
            Tf.Warn(f"Cannot create backdrop: parent path {parent_path} does not exist")
            return None

        unique_name = PrimAuthor.generate_unique_prim_name(
            stage, parent_path, "Backdrop"
        )
        if parent_path.endswith("/"):
            prim_path = f"{parent_path}{unique_name}"
        else:
            prim_path = f"{parent_path}/{unique_name}"

        prim_path = Sdf.Path(prim_path)

        if edit_target:
            layer = edit_target.GetLayer()
        else:
            layer = stage.GetEditTarget().GetLayer()

        if not layer:
            Tf.Warn("No edit target layer found")
            return None

        try:
            primSpec = Sdf.CreatePrimInLayer(layer, prim_path)
            if not primSpec:
                Tf.Warn(f"Failed to create prim spec at {prim_path}")
                return None

            primSpec.typeName = "Backdrop"
            primSpec.specifier = Sdf.SpecifierDef

            position_scale = 1.0 / 1000.0

            # Position
            scaled_pos = Gf.Vec2f(
                position[0] * position_scale, position[1] * position_scale
            )
            posAttrSpec = Sdf.AttributeSpec(
                primSpec, "ui:nodegraph:node:pos", Sdf.ValueTypeNames.Float2
            )
            if posAttrSpec:
                posAttrSpec.default = scaled_pos

            # Size
            scaled_size = Gf.Vec2f(size[0] * position_scale, size[1] * position_scale)
            sizeAttrSpec = Sdf.AttributeSpec(
                primSpec, "ui:nodegraph:node:size", Sdf.ValueTypeNames.Float2
            )
            if sizeAttrSpec:
                sizeAttrSpec.default = scaled_size

            # Description
            if description:
                descAttrSpec = Sdf.AttributeSpec(
                    primSpec, "ui:description", Sdf.ValueTypeNames.Token
                )
                if descAttrSpec:
                    descAttrSpec.default = description

            # Display color
            if color is not None:
                colorAttrSpec = Sdf.AttributeSpec(
                    primSpec,
                    "ui:nodegraph:node:displayColor",
                    Sdf.ValueTypeNames.Float3,
                )
                if colorAttrSpec:
                    colorAttrSpec.default = color

            Tf.Status(f"Created Backdrop prim at {prim_path} with position {position}")
            return prim_path

        except Exception as e:
            Tf.Warn(f"Error creating backdrop prim: {e}")
            import traceback

            traceback.print_exc()
            return None
