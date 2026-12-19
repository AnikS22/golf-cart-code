"""Base MetaUrban config for the dynamic (pedestrian) sidewalk env.

Upstream's SidewalkDynamicMetaUrbanEnv default_config() is missing several keys
that its own example script sets (spawn_*_num, max_actor_num, show_ego_navigation,
...). This mirrors metaurban/examples/drive_in_dynamic_env.py so env.reset() works.
"""


def base_config(seed_count=100, density=1.0):
    return dict(
        crswalk_density=1,
        object_density=0.6,
        use_render=False,
        map="X",
        manual_control=False,
        drivable_area_extension=55,
        height_scale=1,
        show_mid_block_map=False,
        show_ego_navigation=False,
        debug=False,
        horizon=3000,
        on_continuous_line_done=False,
        out_of_route_done=False,
        vehicle_config=dict(
            show_lidar=False,
            show_navi_mark=False,
            show_line_to_navi_mark=False,
            show_dest_mark=False,
            enable_reverse=False,
        ),
        show_sidewalk=True,
        show_crosswalk=True,
        random_spawn_lane_index=False,
        num_scenarios=seed_count,
        accident_prob=0,
        relax_out_of_road_done=True,
        max_lateral_dist=5.0,
        traffic_density=0.0,
        spawn_human_num=int(20 * density),
        spawn_wheelchairman_num=int(1 * density),
        spawn_edog_num=int(2 * density),
        spawn_erobot_num=int(1 * density),
        spawn_drobot_num=int(1 * density),
        max_actor_num=20,
        log_level=50,
        interface_panel=[],
    )
