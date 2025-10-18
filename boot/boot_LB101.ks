// Title: Boot LB101
brakes on.

if (status = "PRELAUNCH") {
    core:part:getmodule("kOSProcessor"):doevent("Open Terminal").
    switch to 0.
    print("Volume switched to archive.").
}