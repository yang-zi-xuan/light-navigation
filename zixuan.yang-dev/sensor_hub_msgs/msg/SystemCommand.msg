# Command published by an Astra client or another lifecycle controller.
uint8 START=1
uint8 OBSERVE=2
uint8 STOP=3

string request_id
uint8 command
string[] stream_names
bool has_max_age
float64 max_age_seconds
