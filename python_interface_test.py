from commonroad.common.file_reader import CommonRoadFileReader
import spot

# ------------------------------- open scenario----- ---------------------------#
scenario_name = 'DEU_Muc-3_1_T-1'
scenario_path = 'unittest_data/'

scenario, planning_problem_set = CommonRoadFileReader(scenario_path + scenario_name + '.xml').open()
planning_problem = list(planning_problem_set.planning_problem_dict.values())[0]
in_lanelets = scenario.lanelet_network.lanelets
dynamicObstacles = scenario.dynamic_obstacles

count = 1

planning_list = [planning_problem]

test = spot.registerScenario(1, in_lanelets, dynamicObstacles, planning_list)
print('Register Scenario:', test)

test = spot.writeScenarioToXML(1, "pyInterfaceTestLanelets.xml")
print('writeScenarioToXML:', test)

out_scenario_path = "Results/Output_pyInterfaceTestLanelets.xml"
out_scenario, _ = CommonRoadFileReader(out_scenario_path).open()
out_lanelets = scenario.lanelet_network.lanelets


def test_same_lanelet_ids():
    in_lanelet_ids = set([l.lanelet_id for l in in_lanelets])
    out_lanelet_ids = set([l.lanelet_id for l in out_lanelets])
    assert in_lanelet_ids == out_lanelet_ids, "out_xml does not contain the same lanelet_ids as in_xml!"


def test_same_lanelet_bounds():
    epsilon = 0
    for in_lanelet in in_lanelets:
        lanelet_id = in_lanelet.lanelet_id
        out_lanelet = next(l for l in out_lanelets if l.lanelet_id == lanelet_id)

        assert len(out_lanelet.left_vertices) == len(in_lanelet.left_vertices), \
            f"left_vertices of {lanelet_id} are of different lengths!"
        assert len(out_lanelet.right_vertices) == len(in_lanelet.right_vertices), \
            f"right_vertices of {lanelet_id} are of different lengths!"

        for in_point, out_point in zip(in_lanelet.left_vertices, out_lanelet.left_vertices):
            assert in_point[0] - epsilon <= out_point[0] <= in_point[0] + epsilon, \
                f"left_vertices of lanelet {lanelet_id} do not match! {in_point} != {out_point}"
            assert in_point[1] - epsilon <= out_point[1] <= in_point[1] + epsilon, \
                f"left_vertices of lanelet {lanelet_id} do not match! {in_point} != {out_point}"
        for in_point, out_point in zip(in_lanelet.right_vertices, out_lanelet.right_vertices):
            assert in_point[0] - epsilon <= out_point[0] <= in_point[0] + epsilon, \
                f"right_vertices of lanelet {lanelet_id} do not match! {in_point} != {out_point}"
            assert in_point[1] - epsilon <= out_point[1] <= in_point[1] + epsilon, \
                f"right_vertices of lanelet {lanelet_id} do not match! {in_point} != {out_point}"
