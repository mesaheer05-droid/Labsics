#include<iostream>
#include<cmath>
int main(){
	float velocity,acceleration,position,time;
	time=1;
	position=0;
	velocity=0;
	acceleration=10;
	while(time!=20){
		velocity+=acceleration*time;
		position+=velocity*time;
		std::cout<<"Position:"<<position<<"\n";
		std::cout<<"Acceleration:"<<acceleration<<"\n";
		std::cout<<"Velocity:"<<velocity<<"\n";
		std::cout<<"Time:"<<time<<"\n";
		time+=1;
	}
	return 0;
}
