/*
 * INA219.h
 *
 *  Created on: Dec 30, 2020
 *      Author: Piotr Smolen <komuch@gmail.com>
 */
#include "main.h"
#ifndef INC_relay_H_
#define INC_relay_H_


int add(int a, int b);
int relay_on();
int relay_off();
int relay_on_status();
int relay_off_status();
int relay_fun_heartbeat();



#endif /* INC_relay_H_ */