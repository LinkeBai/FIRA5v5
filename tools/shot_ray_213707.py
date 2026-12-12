exec(open('tools/shot_failure_213707.py',encoding='utf-8-sig').read().split('for key')[0])
for x in a[-2:]:print({k:v for k,v in x['control_detail'].items() if k in ['centre_ray_goal_y','centre_ray_corner','shot_heading_error','shot_lateral','shot_projected_goal_y','corner_goal_y']})
