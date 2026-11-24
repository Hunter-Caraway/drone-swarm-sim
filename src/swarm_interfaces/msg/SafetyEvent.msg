Meta meta
string rule_id                         # e.g. "REQ-SAF-3"
uint8 ACTION_REJECT=0
uint8 ACTION_CLAMP=1
uint8 ACTION_HOLD=2
uint8 ACTION_HOLD_FAILED=3             # a HOLD that could not be supported is never reported as success
uint8 action
string detail
