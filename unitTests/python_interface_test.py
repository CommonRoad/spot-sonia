from commonroad.common.file_reader import CommonRoadFileReader
from commonroad.geometry.shape import Rectangle, Circle, Polygon, ShapeGroup
import sys
import os
import pytest

# TODO Fix paths

sys.path.insert(1, os.path.join(sys.path[0], '../'))
import spot

# ------------------------------- open scenario----- ---------------------------#


@pytest.fixture(scope="module", autouse=True)
def open_scenario():
    dir_path = os.path.dirname(os.path.realpath(__file__)) + '/'
    scenario_name = 'DEU_Muc-3_1_T-1'
    scenario_path = 'unittest_data/'

    scenario, planning_problem_set = CommonRoadFileReader(
        dir_path + scenario_path + scenario_name + '.xml'
    ).open()

    return scenario, planning_problem_set


def test_register_and_write_scenario(open_scenario):
    planning_problem_set = open_scenario[1]
    scenario = open_scenario[0]
    planning_problem = list(planning_problem_set.planning_problem_dict.values())[0]
    planning_list = [planning_problem]
    in_lanelets = scenario.lanelet_network.lanelets
    in_dynamic_obstacles = scenario.dynamic_obstacles

    test = spot.registerScenario(1, scenario.lanelet_network, in_dynamic_obstacles, planning_list)
    print('Register Scenario:', test)

    # Get the current working directory
    cwd = os.getcwd()

    # Print the current working directory
    print("Current working directory: {0}".format(cwd))

    # TODO
    test = spot.writeScenarioToXML(1, "pyInterfaceTestLanelets")
    print('writeScenarioToXML:', test)
    out_scenario_path = "results/Output_pyInterfaceTestLanelets.xml"
    out_scenario, _ = CommonRoadFileReader(out_scenario_path).open()


def compare_shapes(in_shape, out_shape, obstacle_id):
    # open_scenario()
    if isinstance(in_shape, Rectangle):
        assert (
            in_shape.length == out_shape.length
        ), f"different lengths for obstacle {obstacle_id}"
        assert (
            in_shape.width == out_shape.width
        ), f"different widths for obstacle {obstacle_id}"
    elif isinstance(in_shape, Circle):
        assert (
            in_shape.radius == out_shape.radius
        ), f"different radii for obstacle {obstacle_id}"
    elif isinstance(in_shape, Polygon):
        assert (
            in_shape.vertices == out_shape.vertices
        ), f"different vertices for obstacle {obstacle_id}"
    elif isinstance(in_shape, ShapeGroup):
        assert len(in_shape.shapes) == len(out_shape.shapes)
        for i in range(len(in_shape.shapes)):
            assert type(in_shape.shapes[i]) is type(out_shape.shapes[i])
            compare_shapes(in_shape.shapes[i], out_shape.shapes[i], obstacle_id)
    else:
        assert False, f"invalid shape type for obstacle {obstacle_id}: {type(in_shape)}"


def test_same_lanelet_ids(open_scenario):
    scenario = open_scenario[0]
    in_lanelet_ids = set([l.lanelet_id for l in scenario.lanelet_network.lanelets])
    out_lanelet_ids = set([l.lanelet_id for l in scenario.lanelet_network.lanelets])
    assert (
        in_lanelet_ids == out_lanelet_ids
    ), "out_xml does not contain the same lanelet_ids as in_xml"


def test_same_lanelet_bounds(open_scenario):
    scenario = open_scenario[0]
    epsilon = 0
    for in_lanelet in scenario.lanelet_network.lanelets:
        lanelet_id = in_lanelet.lanelet_id
        out_lanelet = next(
            l for l in scenario.lanelet_network.lanelets if l.lanelet_id == lanelet_id
        )

        assert len(out_lanelet.left_vertices) == len(
            in_lanelet.left_vertices
        ), f"left_vertices of {lanelet_id} are of different lengths!"
        assert len(out_lanelet.right_vertices) == len(
            in_lanelet.right_vertices
        ), f"right_vertices of {lanelet_id} are of different lengths!"

        for in_point, out_point in zip(
            in_lanelet.left_vertices, out_lanelet.left_vertices
        ):
            assert (
                in_point[0] - epsilon <= out_point[0] <= in_point[0] + epsilon
            ), f"left_vertices of lanelet {lanelet_id} do not match! {in_point} != {out_point}"
            assert (
                in_point[1] - epsilon <= out_point[1] <= in_point[1] + epsilon
            ), f"left_vertices of lanelet {lanelet_id} do not match! {in_point} != {out_point}"
        for in_point, out_point in zip(
            in_lanelet.right_vertices, out_lanelet.right_vertices
        ):
            assert (
                in_point[0] - epsilon <= out_point[0] <= in_point[0] + epsilon
            ), f"right_vertices of lanelet {lanelet_id} do not match! {in_point} != {out_point}"
            assert (
                in_point[1] - epsilon <= out_point[1] <= in_point[1] + epsilon
            ), f"right_vertices of lanelet {lanelet_id} do not match! {in_point} != {out_point}"


def test_same_static_obstacle_ids(open_scenario):
    scenario = open_scenario[0]
    in_obstacle_ids = set([o.obstacle_id for o in scenario.static_obstacles])
    out_obstacle_ids = set([o.obstacle_id for o in scenario.static_obstacles])
    assert (
        in_obstacle_ids == out_obstacle_ids
    ), "out_xml does not contain the same obstacle_ids as in_xml"


def test_same_static_obstacle_params(open_scenario):
    scenario = open_scenario[0]
    for in_obstacle in scenario.static_obstacles:
        obstacle_id = in_obstacle.obstacle_id
        out_obstacle = next(
            o for o in scenario.static_obstacles if o.obstacle_id == obstacle_id
        )

        # test obstacle_shape
        in_shape = in_obstacle.obstacle_shape
        out_shape = out_obstacle.obstacle_shape

        assert type(out_shape) is type(
            in_shape
        ), f"different shapes for obstacle {obstacle_id}"
        compare_shapes(in_shape, out_shape, obstacle_id)

        # test initial_state
        in_istate = in_obstacle.initial_state
        out_istate = out_obstacle.initial_state
        assert (
            in_istate.position[0] == out_istate.position[0]
        ), f"different initial positions for obstacle {obstacle_id}"
        assert (
            in_istate.position[1] == out_istate.position[1]
        ), f"different initial positions for obstacle {obstacle_id}"
        assert (
            in_istate.orientation == out_istate.orientation
        ), f"different initial orientations for obstacle {obstacle_id}"


def test_same_dynamic_obstacle_ids(open_scenario):
    scenario = open_scenario[0]
    in_obstacle_ids = set([o.obstacle_id for o in scenario.dynamic_obstacles])
    out_obstacle_ids = set([o.obstacle_id for o in scenario.dynamic_obstacles])
    assert (
        in_obstacle_ids == out_obstacle_ids
    ), "out_xml does not contain the same obstacle_ids as in_xml"


def test_same_dynamic_obstacle_params(open_scenario):
    scenario = open_scenario[0]

    for in_obstacle in scenario.dynamic_obstacles:
        obstacle_id = in_obstacle.obstacle_id
        out_obstacle = next(
            o for o in scenario.dynamic_obstacles if o.obstacle_id == obstacle_id
        )

        # test obstacle_shape
        in_shape = in_obstacle.obstacle_shape
        out_shape = out_obstacle.obstacle_shape

        assert type(out_shape) is type(
            in_shape
        ), f"different shapes for obstacle {obstacle_id}"
        compare_shapes(in_shape, out_shape, obstacle_id)

        # test initial_state
        in_istate = in_obstacle.initial_state
        out_istate = out_obstacle.initial_state
        assert (
            in_istate.position[0] == out_istate.position[0]
        ), f"different initial positions for obstacle {obstacle_id}"
        assert (
            in_istate.position[1] == out_istate.position[1]
        ), f"different initial positions for obstacle {obstacle_id}"
        assert (
            in_istate.orientation == out_istate.orientation
        ), f"different initial orientations for obstacle {obstacle_id}"
        assert (
            in_istate.velocity == out_istate.velocity
        ), f"different initial velocities for obstacle {obstacle_id}"
