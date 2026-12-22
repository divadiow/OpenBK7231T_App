// The SDK leaves partially allocated discovery tables behind on failure.
// Its delete routine assumes the outer (zero-initialised) table exists.
#include "../../sdk/OpenRTL87X0C/component/common/bluetooth/realtek/sdk/src/ble/profile/client/gcs_client.c"

void Z2_GcsRegistrationFailed(void)
{
	if(gcs_table) gcs_delete_client();
	gcs_link_num = 0;
	gcs_client_cb = NULL;
}
