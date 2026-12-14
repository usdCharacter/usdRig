/* Every public ovRig header compiles as C11 on its own and together, so the
 * Rust crates (and any other C consumer) see a plain C ABI. */
#include "ovrig/abi.h"
#include "ovrig/deform.h"
#include "ovrig/graph.h"
#include "ovrig/live.h"
#include "ovrig/render.h"
#include "ovrig/scene.h"

#include <stdio.h>

int
main(void)
{
    ovrig_status_t status =
        ovrig_deform_available() ? OVRIG_OK : OVRIG_UNAVAILABLE;
    if (ovrig_render_backend_available(OVRIG_RENDER_NULL) &&
        status == OVRIG_UNAVAILABLE) {
        printf("testOvrigHeaders: ok\n");
        return 0;
    }
    fprintf(stderr, "FAIL: header contract\n");
    return 1;
}
