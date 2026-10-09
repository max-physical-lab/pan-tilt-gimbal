/**
 * Motor-control HTTP: the reviewed client owns the control-owner identity and idempotency keys,
 * so the pages reuse it as is instead of re-deriving that protocol.
 */
import {createGimbalControlApiClient} from './control-client.mjs';

export const createControlApi = () => createGimbalControlApiClient();
