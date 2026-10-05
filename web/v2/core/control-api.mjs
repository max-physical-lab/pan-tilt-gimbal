/**
 * Motor-control HTTP: the reviewed client from the v1 panel owns the control-owner identity and
 * idempotency keys, so v2 reuses it as is instead of re-deriving that protocol.
 */
import {createGimbalControlApiClient} from '/gimbal_control_api_client.mjs';

export const createControlApi = () => createGimbalControlApiClient();
