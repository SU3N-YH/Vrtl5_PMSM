
# PlanAhead Launch Script for Post-Synthesis floorplanning, created by Project Navigator

create_project -name Vrtl5_PMSM -dir "E:/SUEN27/Vrtl5_PMSM/planAhead_run_2" -part xc6slx25ftg256-2
set_property design_mode GateLvl [get_property srcset [current_run -impl]]
set_property edif_top_file "E:/SUEN27/Vrtl5_PMSM/Top_5PMSM.ngc" [ get_property srcset [ current_run ] ]
add_files -norecurse { {E:/SUEN27/Vrtl5_PMSM} {ipcore_dir} }
add_files [list {ipcore_dir/cordic.ncf}] -fileset [get_property constrset [current_run]]
add_files [list {ipcore_dir/MTPL_18x18.ncf}] -fileset [get_property constrset [current_run]]
add_files [list {ipcore_dir/MTPL_18x35.ncf}] -fileset [get_property constrset [current_run]]
set_property target_constrs_file "main.ucf" [current_fileset -constrset]
add_files [list {main.ucf}] -fileset [get_property constrset [current_run]]
link_design
