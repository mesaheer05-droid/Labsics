#include "raylib.h"
#include "raygui.h"
#include "include/anim1.h"
#include<iostream>
int screenHeight=800;
int screenWidth=1000;
void updater::Draw(int choice, float sides){
	InitWindow(screenWidth,screenHeight,"Demo");
	SetTargetFPS(60);
	updater::posx=50;
	updater::posy=50;
	updater::velx=6;
	updater::vely=6;
	int dimension;
	while(!WindowShouldClose()){
		BeginDrawing();
		ClearBackground(BLACK);
		switch(choice){
		case 1:
		    dimension=sides;
		    DrawRectangle(posx-50,posy-50,sides,sides,WHITE);
		    updater::updt(dimension);
		    break;
		case 2:
	            dimension=sides;
		    DrawCircle(posx-50,posy-50,sides,WHITE);
		    updater::updt(dimension);
		    break;
		default:{
			break;}
	}
      		EndDrawing();
	}
	CloseWindow();
}
void updater::updt(int dim){
	posx+=velx;
	posy+=vely;
	if(posx-51+dim>=screenWidth || posx+dim<=0){
		velx*=-1;
	}
	if(posy-51+dim>=screenHeight || posy+dim<=0){
		vely*=-1;
	}
}
