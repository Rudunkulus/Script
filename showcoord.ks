clearScreen.
set ch to "".
until ch = "g" {
    // check inputs
    if terminal:input:haschar {
        set ch to terminal:input:getchar().
    } else {
        set ch to "".
    }
    print ship:longitude at (1,1).
    print ship:latitude at (1,2).
}