#ifndef TRANSPORT_H
#define TRANSPORT_H

#include "main.h"

void get_down(int speed);			//下沉去抓
void get_up(int speed);				//抓完起来
void go_left1(int speed);			//左转开始放
void put_down1(int speed);			//放下
void go_left2(int speed);			
void put_down2(int speed);		
void go_left3(int speed);			
void put_down3(int speed);		
void go_right1(int speed);
void go_right2(int speed);
void go_right3(int speed);
void put_down4(int speed);
void return_mid(int speed);		//回中

void grab(int speed);					//抓紧
void release(int speed);			//松开


void place_platform(int speed); //放置地台
void left1(int speed);
void left2(int speed);
void left3(int speed);
void right1(int speed);
void right2(int speed);
void right3(int speed);
void put(int speed,int where);
#endif
