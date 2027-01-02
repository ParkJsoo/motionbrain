#include "imu_packet_window.h"
#include <assert.h>

int main(void)
{
    ImuPacketWindow window = {0};
    assert(!ImuPacketTake(&window, 0, 40));
    ImuPacketSample(&window, 0, 1);
    assert(ImuPacketTake(&window, 39, 40));
    assert(!ImuPacketTake(&window, 39, 40));
    ImuPacketSample(&window, 40, 1);
    assert(!ImuPacketTake(&window, 80, 40));
    ImuPacketSample(&window, 90, 1);
    ImuPacketSample(&window, 95, 0);
    assert(!ImuPacketTake(&window, 96, 40));
    ImuPacketSample(&window, 100, 1);
    ImuPacketSample(&window, 150, 1);
    assert(ImuPacketTake(&window, 151, 40));
    ImuPacketSample(&window, UINT32_MAX - 19U, 1);
    assert(ImuPacketTake(&window, 19, 40));
    ImuPacketSample(&window, UINT32_MAX - 19U, 1);
    assert(!ImuPacketTake(&window, 20, 40));
    return 0;
}
