/* CH585M 主板。默认 2.4G，make usb 单独生成有线联调版。 */
#include "board_app.h"

int main(void)
{
    board_app_init();
    while (1) board_app_task();
}
