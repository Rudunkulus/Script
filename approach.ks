// imports
runPath("0:/lib/navball.ks").
runPath("0:/lib/number_to_string.ks").

// parameters
set alt_target to 2000. //ship:altitude.
set g to 9.806.
set vz_max to 4.
set heading_target to 90.
set roll_angle_target to 0.
set roll_angle_max to 30.
set roll_angle_turn to 20.
set v_min to 35.
set v_max_flaps to 80.
set pitch_trim to 1.75. // at 4000 m and 100 m/s 
set pitch_angle_target to 0.
set heading_controller_type to 0. // 0 = target waypoint
                                  // 1 = align with runway
                                  // 2 = final approach, only ruder 

// Waypoints
set rwy_lat to 28.61284.
set rwy_lng to -80.61779.
// set rwy_alt to 79.
set rwy_heading to 270.
set waypoints to list().
// final aproach
waypoints:add(list(rwy_lat, addToGeo(rwy_lng, 15000), 2000)).
waypoints:add(list(rwy_lat, addToGeo(rwy_lng, 5000), 1000)).
waypoints:add(list(rwy_lat, addToGeo(rwy_lng, 2000), 400)).
waypoints:add(list(rwy_lat, rwy_lng, 300)).

// init PIDs
// heading
set heading_pid to pidLoop(10,0,0,-roll_angle_max, roll_angle_max).
set heading_pid:setpoint to 0.
// dy
set dy_pid to pidLoop(0.025,0.0001,0).
set dy_pid:setpoint to 0.
// vy
set vz_pid to pidLoop(1,0,0, -roll_angle_max, roll_angle_max).
set vz_pid:setpoint to rwy_lat.
// roll
set roll_angle_pid to pidLoop(0.01,0,0.001,-1,1).
set roll_angle_pid:setpoint to roll_angle_target.
// alt
set alt_pid to pidLoop(0.1,0,0.05,-10, vz_max).
set alt_pid:setpoint to alt_target.
// vz
set vz_pid to pidLoop(0.1,0.5,0, -30, 30).
// pitch
set pitch_angle_pid to pidLoop(0.05,0,0.001,-1,1).

set heading_old to 0.
set dt_target to 1/20.
set dt to dt_target.
set t_old to 0.

// init teminal (50w x 36h)
clearScreen.

print "Script running" at (1,1).
print "Press 'g' to stop." at (1,2).
print "Current waypoint:" at (1,4).
print "N" at (31,4).
print "E" at (46,4).
print "Current position:" at (1,5).
print "N" at (31,5).
print "E" at (46,5).
print "Distance:" at (1,6).
print "Treshold:" at (1,7).
print "Hz:" at (44,0).
print "Heading Controller Type: " at (1,8).

local row_index is list(14,25).
for row in row_index {
    print "------------------------------------------------" at (1,row+1).
    print "target  |          |         |         |" at (1,row+2).
    print "current |          |         |         |" at (1,row+3).
    print "kp      |          |         |         |" at (1,row+4).
    print "ki      |          |         |         |" at (1,row+5).
    print "kd      |          |         |         |" at (1,row+6).
    print "cmd     |          |         |         |" at (1,row+7).
    print "max     |          |         |         |" at (1,row+8).
    print "min     |          |         |         |" at (1,row+9).
}
print "roll      dy         vy        heading    angle" at (1,14).
print "pitch                altitude  v_vert     angle" at (1,25).

set ch to "".
set counter to 0.
until ch = "g" {
    // time shenanigans
    wait dt_target.
    set t_now to time:seconds.
    set dt to t_now-t_old.
    set t_old to t_now.
    print padding(1/dt, 2, 0) at (47,0).

    // check inputs
    if terminal:input:haschar {
        set ch to terminal:input:getchar().
    } else {
        set ch to "".
    }
    if ch = "7" {set alt_target to alt_target-100.}
    if ch = "9" {set alt_target to alt_target+100.}
    // if ch = "7" {set vz_target to vz_target-10.}
    // if ch = "9" {set vz_target to vz_target+10.}
    // if ch = "7" {set pitch_angle_target to pitch_angle_target-10.}
    // if ch = "9" {set pitch_angle_target to pitch_angle_target+10.}
    if ch = "4" {set heading_target to heading_target-90.}
    if ch = "6" {set heading_target to heading_target+90.}
    // if ch = "4" {set roll_angle_target to roll_angle_target-10.}
    // if ch = "6" {set roll_angle_target to roll_angle_target+10.}

    set heading_current to compass_for().
    set lng_current to ship:longitude.
    set lat_current to ship:latitude.

    // waypoint controller
    set d_north to geoToDistance(lat_current, waypoints[0][0]).
    set d_east to geoToDistance(lng_current, waypoints[0][1]).
    set heading_target_waypoint to 90-arcTan2(d_north, d_east).
    set distance_to_waypoint to sqrt(d_east^2 + d_north^2).
    // print "heading_target: " + heading_target at (1,9).

    // get angle to next waypoint
    set d_north_next to geoToDistance(waypoints[0][0], waypoints[1][0]).
    set d_east_next to geoToDistance(waypoints[0][1], waypoints[1][1]).
    set heading_next to 90-arcTan2(d_north_next, d_east_next).
    set heading_diff to headingDiff(heading_next, heading_current).
    set gamma to 0.5 * wrapAngle(heading_diff-180).
    set distance_to_waypoint_treshold to abs(ship:groundspeed^2 / (tan(roll_angle_turn) * g * tan(gamma))).
    set waypoints[0][1] to addToGeo(rwy_lng, 15000+distance_to_waypoint_treshold).

    if heading_controller_type = 0 {
        if distance_to_waypoint < distance_to_waypoint_treshold {
            // waypoints:remove(0).
            set heading_controller_type to 1.
            // set heading_target to rwy_heading.
            // if gamma < 0 {
            //     set roll_angle_target to roll_angle_turn.
            // } else {
            //     set roll_angle_target to -roll_angle_turn.
            // }
            // dy_pid:reset().
        }
    }

    // radius controller
    if heading_controller_type = 1 {
        set roll_angle_target to arcTan(ship:groundspeed^2/(distance_to_waypoint*g*tan(gamma))).
        print "roll_target: " + round(roll_angle_target,2) at (1,10).
        print "d: " + distance_to_waypoint at (1,11).
        if abs(heading_diff) < 5 {
            set heading_controller_type to 2.
            set heading_target_waypoint to rwy_heading.
        }
    }
    
    
    // // dy controller
    // set dy_error to geoToDistance(lat_current, rwy_lat).
    // set vy_target to dy_pid:update(time:seconds, dy_error).

    // // vy "controller"
    // set heading_diff_vy to headingDiff(heading_current, rwy_heading).
    // set vy_current to ship:groundspeed * sin(heading_diff_vy).
    // set heading_target_temp to -arcSin(max(min(vy_target/ship:groundspeed,1),-1))+rwy_heading.
    // set heading_target_vy to wrapAngle(heading_target_temp,360).

    // heading controller
    if heading_controller_type = 0 {
        set heading_target to heading_target_waypoint.
    }if heading_controller_type = 2 {
        set heading_target to rwy_heading.
    }
    set heading_pid:setpoint to 0.
    set heading_error to headingDiff(heading_target, heading_current).
    set roll_angle_target_heading_ctrl to heading_pid:update(time:seconds, heading_error).

    // roll controller
    if heading_controller_type <> 1 {
        set roll_angle_target to roll_angle_target_heading_ctrl.
    }
    set roll_angle_pid:setpoint to roll_angle_target.
    set roll_angle_current to roll_for().
    set roll_cmd to roll_angle_pid:update(time:seconds, roll_angle_current).
    set ship:control:roll to roll_cmd.

    // alt controller
    set alt_pid:setpoint to alt_target.
    set alt_current to ship:altitude.
    set vz_target to alt_pid:update(time:seconds, alt_current).
    print padding(vz_target, 2, 3) at (22,32).

    // vz controller
    // set vz_target to (arcSin(vz_target/ship:airspeed) + pitch_trim)/cos(roll_angle_current).
    set vz_pid:setpoint to vz_target.
    set vz_current to ship:verticalspeed.
    set pitch_angle_target to vz_pid:update(time:seconds, vz_current) + pitch_trim.

    // pitch controller
    set pitch_angle_current to pitch_for().
    set pitch_angle_pid:setpoint to pitch_angle_target.
    set pitch_cmd to pitch_angle_pid:update(time:seconds, pitch_angle_current).
    set ship:control:pitch to pitch_cmd.

    // // radius
    // set heading_rate to headingDiff(heading_old, heading_current) / dt.
    // print "Heading rate: " + heading_rate at (1,10).
    // if heading_rate < 0.0000001 {
    //     print "Radius: inf           " at (1,9).
    // } else {
    //     set radius to abs(ship:groundspeed / tan(heading_rate)).
    //     print "Radius: " + round(radius) at (1,9).
    // }
    // set heading_old to heading_current.

    // // update outputs
    if mod(counter,5) = 0 {
        updateTerminal().
    }

    set counter to counter+1.
}

clearScreen.
print "aborted".
set SHIP:CONTROL:PITCH TO 0.
SET SHIP:CONTROL:ROLL TO 0.
SET SHIP:CONTROL:YAW TO 0.

// saturation function
function saturation {
    parameter value, min_value, max_value.
    if not (defined max_value) {
        set max_value to abs(min_value).
        set min_value to 0 - max_value.
    }
    return min(max(min_value, value), max_value).
}

// wrap to +-180
function headingDiff {
    parameter cur, tar.
    local diff is mod(tar - cur,360).
    set diff to wrapAngle(diff).
    return diff.
}

function wrapAngle {
    parameter angle, limit is 180.
    if angle > limit {
        until angle <= limit { set angle to angle-360. }
    }
    if angle <= limit-360 {
        until angle > limit-360 { set angle to angle+360. }
    }
    return angle.
}

function addToGeo {
    parameter geo, d.
    return headingDiff(0,geo + 360/40075017 * d).
}

function geoToDistance {
    parameter geo1, geo2.
    local diff_geo is headingDiff(geo1, geo2).
    return diff_geo * 40075017 / 360.
}

function updateTerminal {
    // misc
    print padding(waypoints[0][0], 3, 6) at (19,4).
    print padding(waypoints[0][1], 3, 6) at (34,4).
    print padding(lat_current, 3, 6) at (19,5).
    print padding(lng_current, 3, 6) at (34,5).
    print padding(distance_to_waypoint, 5, 0) + " m   " at (19,6).
    print padding(distance_to_waypoint_treshold, 4, 0) + " m   " at (20,7).
    print heading_controller_type at (27,8).

    // // dy
    // print padding(dy_error, 5, 0) at (12,16).
    // // print padding(lat_current, 3, 2) at (12,17).
    // print padding(dy_pid:pterm, 3, 2) at (12,18).
    // print padding(dy_pid:iterm, 3, 2) at (12,19).
    // print padding(dy_pid:dterm, 3, 2) at (12,20).
    // print padding(vy_target, 4, 1) at (12,21).

    // // vy
    // print padding(vy_target, 3, 2) at (22,16).
    // print padding(vy_current, 3, 2) at (22,17).
    // print padding(heading_target_vy, 3, 2) at (22,21).

    // heading
    print padding(heading_target, 3, 2) at (32,16).
    print padding(heading_current, 3, 2) at (32,17).
    print padding(heading_pid:pterm, 3, 2) at (32,18).
    print padding(heading_pid:iterm, 3, 2) at (32,19).
    print padding(heading_pid:dterm, 3, 2) at (32,20).
    print padding(roll_angle_target, 2, 3) at (32,21).
    print padding(heading_error, 3, 2) at (32,23).

    // roll angle
    print padding(roll_angle_target, 3, 2) at (42,16).
    print padding(roll_angle_current, 3, 2) at (42,17).
    print padding(roll_angle_pid:pterm, 1, 4) at (42,18).
    print padding(roll_angle_pid:iterm, 1, 4) at (42,19).
    print padding(roll_angle_pid:dterm, 1, 4) at (42,20).
    print padding(roll_cmd, 2, 3) at (32,21).

    // altitude
    print padding(alt_target, 5, 0) at (22,27).
    print padding(alt_current, 5, 0) at (22,28).
    print padding(alt_pid:pterm, 1, 4) at (22,29).
    print padding(alt_pid:iterm, 1, 4) at (22,30).
    print padding(alt_pid:dterm, 1, 4) at (22,31).

    // vz
    print padding(vz_target, 2, 3) at (32,27).
    print padding(vz_current, 2, 3) at (32,28).
    print padding(vz_pid:pterm, 1, 4) at (32,29).
    print padding(vz_pid:iterm, 1, 4) at (32,30).
    print padding(vz_pid:dterm, 1, 4) at (32,31).
    print padding(pitch_angle_target, 2, 3) at (32,32).

    // pitch angle
    print padding(pitch_angle_target, 2, 3) at (42,27).
    print padding(pitch_angle_current, 2, 3) at (42,28).
    print padding(pitch_angle_pid:pterm, 1, 4) at (42,29).
    print padding(pitch_angle_pid:iterm, 1, 4) at (42,30).
    print padding(pitch_angle_pid:dterm, 1, 4) at (42,31).
    print padding(pitch_cmd, 1, 4) at (42,32).
}