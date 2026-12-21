import io

import numpy as np
import pytest

from yourdfpy import urdf


def _mimic_chain_xml(joint_type, reverse=False, multipliers=(2.0, -3.0)):
    """Build a mimic chain with separate branches in the link tree."""
    joints = [
        f"""<joint name="drive" type="{joint_type}">
            <parent link="base"/><child link="drive_link"/>
            <origin xyz="1 0 0"/><axis xyz="0 0 1"/>
        </joint>""",
        f"""<joint name="first" type="{joint_type}">
            <parent link="base"/><child link="first_link"/>
            <origin xyz="0 2 0"/><axis xyz="0 0 1"/>
            <mimic joint="drive" multiplier="{multipliers[0]}" offset="0.1"/>
        </joint>""",
        f"""<joint name="second" type="{joint_type}">
            <parent link="base"/><child link="second_link"/>
            <origin xyz="0 0 3"/><axis xyz="0 0 1"/>
            <mimic joint="first" multiplier="{multipliers[1]}" offset="0.2"/>
        </joint>""",
    ]
    if reverse:
        joints.reverse()
    return f"""<robot name="mimic_chain">
        <link name="base"/><link name="drive_link"/>
        <link name="first_link"/><link name="second_link"/>
        {''.join(joints)}
    </robot>"""


@pytest.mark.parametrize("joint_type", ["continuous", "prismatic"])
@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("multipliers", [(2.0, -3.0), (0.0, -3.0), (2.0, 0.0)])
@pytest.mark.parametrize("configuration_type", ["dict", "list"])
def test_mimic_chain(joint_type, reverse, multipliers, configuration_type):
    """Resolve every mimic dependency for initial and updated scene transforms."""
    xml = _mimic_chain_xml(joint_type, reverse, multipliers)
    model = urdf.URDF.load(io.StringIO(xml), build_collision_scene_graph=True)
    assert model.actuated_joint_names == ["drive"]

    for position in [None, 0.4, -0.2, 0.0]:
        if position is None:
            position = 0.0
        elif configuration_type == "dict":
            model.update_cfg({"drive": position})
        else:
            model.update_cfg([position])
        first_position = multipliers[0] * position + 0.1
        second_position = multipliers[1] * first_position + 0.2
        for name, value, origin in [
            ("drive", position, [1, 0, 0]),
            ("first", first_position, [0, 2, 0]),
            ("second", second_position, [0, 0, 3]),
        ]:
            expected = np.eye(4)
            expected[:3, 3] = origin
            if joint_type == "prismatic":
                expected[2, 3] += value
            else:
                cosine, sine = np.cos(value), np.sin(value)
                expected[:2, :2] = [[cosine, -sine], [sine, cosine]]
            for collision in [False, True]:
                np.testing.assert_allclose(
                    model.get_transform(name + "_link", collision_geometry=collision),
                    expected,
                    atol=1e-14,
                )
        np.testing.assert_allclose(model.cfg, [position])


@pytest.mark.parametrize("master", ["first", "second"])
def test_mimic_cycle(master):
    """Reject self-references and cycles instead of traversing indefinitely."""
    xml = _mimic_chain_xml("continuous").replace('joint="drive"', f'joint="{master}"')
    with pytest.raises(ValueError, match="Mimic joint cycle"):
        urdf.URDF.load(io.StringIO(xml))


@pytest.mark.parametrize("master", ["missing", "fixed"])
def test_mimic_chain_unactuated_master(master, caplog):
    """Preserve zero-input fallback while composing every mimic offset."""
    xml = _mimic_chain_xml("prismatic")
    if master == "missing":
        xml = xml.replace('joint="drive"', 'joint="missing"')
    else:
        xml = xml.replace('name="drive" type="prismatic"', 'name="drive" type="fixed"')
    model = urdf.URDF.load(io.StringIO(xml))
    assert "not actuated" in caplog.text
    assert model.get_transform("first_link")[2, 3] == pytest.approx(0.1)
    assert model.get_transform("second_link")[2, 3] == pytest.approx(2.9)
