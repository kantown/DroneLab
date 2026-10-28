# MUST 8 for an image that never drives PWM, at the source: none of the files it compiles includes servo.h or names
# TIM3, the servo's timer, or CCER, the register that enables a timer channel's output. Run with -DSOURCE_LIST, a file
# of paths, one a line.

file(STRINGS "${SOURCE_LIST}" sources)
if(NOT sources)
    message(FATAL_ERROR "no sources in ${SOURCE_LIST}")
endif()
foreach(source IN LISTS sources)
    file(READ "${source}" text)
    foreach(word servo.h TIM3 CCER)
        string(FIND "${text}" "${word}" at)
        if(NOT at LESS 0)
            message(FATAL_ERROR "${source} names ${word}, in an image that must never drive PWM")
        endif()
    endforeach()
endforeach()
list(LENGTH sources count)
message(STATUS "${count} sources, none naming servo.h, TIM3 or CCER")
