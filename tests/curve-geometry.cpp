#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>
using namespace std;

static constexpr double PI=3.141592653589793238462643383279502884;
struct Vec2 {
    double x=0,y=0;
    Vec2()=default; Vec2(double a,double b):x(a),y(b){}
    Vec2 operator+(const Vec2&o)const{return {x+o.x,y+o.y};}
    Vec2 operator-(const Vec2&o)const{return {x-o.x,y-o.y};}
    Vec2 operator*(double s)const{return {x*s,y*s};}
    Vec2 operator/(double s)const{return {x/s,y/s};}
};
static double dot2(const Vec2&a,const Vec2&b){return a.x*b.x+a.y*b.y;}
static double cross2(const Vec2&a,const Vec2&b){return a.x*b.y-a.y*b.x;}
static double len2(const Vec2&a){return sqrt(dot2(a,a));}
static double dist2(const Vec2&a,const Vec2&b){return len2(a-b);}
static Vec2 perp_left(const Vec2&a){return {-a.y,a.x};}
static Vec2 perp_right(const Vec2&a){return {a.y,-a.x};}
#include "../src/curve_geometry.hpp"

static int failures=0;
static void check(bool ok,const char* name,double value=0,double expected=0){
    if(!ok){++failures;fprintf(stderr,"FAIL %s value=%.12f expected=%.12f\n",name,value,expected);}
}
static void close(double a,double b,double tol,const char* name){check(fabs(a-b)<=tol,name,a,b);}

int main(){
    using namespace curve_geom;
    auto circle_of=[](Vec2 c,double r){
        Profile p; p.outer.edges.push_back(Edge::arc(c,r,0.,2.0*cg_pi)); p.source_has_arcs=true; return p;
    };
    auto square_of=[](double lo,double hi){
        return profile_from_point_rings({{lo,lo},{hi,lo},{hi,hi},{lo,hi}},{});
    };

    auto circle=circle_of({0,0},10);
    close(circle.area(),100*PI,1e-6,"circle area");
    auto cb=circle.bounds();
    close(cb.lo.x,-10,1e-9,"circle bbox lo x");
    close(cb.lo.y,-10,1e-9,"circle bbox lo y");
    close(cb.hi.x,10,1e-9,"circle bbox hi x");
    close(cb.hi.y,10,1e-9,"circle bbox hi y");
    check(point_in_profile(circle,{0,0})>0,"circle centre inside");
    check(point_in_profile(circle,{10,0})==0,"circle boundary");
    check(point_in_profile(circle,{11,0})<0,"circle outside");

    auto big_square=square_of(-10,10);
    close(shared_area(circle,big_square,1e-8),100*PI,2e-3,"circle in square area");
    auto small_square=square_of(-5,5);
    close(shared_area(circle,small_square,1e-8),100,2e-3,"square in circle area");
    check(profiles_overlap(circle,small_square,1e-8),"containment overlap");

    auto c2=circle_of({10,0},10);
    const double lens=200*acos(0.5)-5*sqrt(300.0);
    close(shared_area(circle,c2,1e-8),lens,3e-2,"two-circle lens area");
    check(profiles_overlap(circle,c2,1e-8),"two-circle overlap");

    auto far=circle_of({30,0},10);
    check(!profiles_overlap(circle,far,1e-8),"disjoint circles");

    auto tess=circle.outer.tessellate(0.01);
    check(tess.size()>=8,"circle tessellated");
    for(Vec2 p:tess) close(len2(p),10,0.011,"circle tessellation radius");

    auto moving=circle_of({0,0},5);
    auto obstacle=circle_of({20,0},5);
    auto intervals=collision_intervals_along(moving,obstacle,{1,0},{0,0},0,20);
    check(!intervals.empty(),"translation collision interval exists");
    if(!intervals.empty()){
        check(intervals.front().lo>=10-1e-5,"translation collision starts at tangency",intervals.front().lo);
        check(intervals.back().hi>=20-1e-5,"translation collision reaches domain end",intervals.back().hi);
    }

    auto round_rect=Profile{};
    round_rect.outer.edges.push_back(Edge::line({10,0},{30,0}));
    round_rect.outer.edges.push_back(Edge::arc({30,10},10,-cg_pi/2,cg_pi));
    round_rect.outer.edges.push_back(Edge::line({30,20},{10,20}));
    round_rect.outer.edges.push_back(Edge::arc({10,10},10,cg_pi/2,cg_pi));
    close(round_rect.area(),400+100*PI,2e-3,"rounded rectangle area");
    auto rb=round_rect.bounds();
    close(rb.lo.x,0,1e-9,"rounded bbox lo x");
    close(rb.hi.x,40,1e-9,"rounded bbox hi x");
    close(rb.lo.y,0,1e-9,"rounded bbox lo y");
    close(rb.hi.y,20,1e-9,"rounded bbox hi y");

    if(failures){fprintf(stderr,"curve geometry tests failed: %d\n",failures);return 1;}
    printf("curve geometry tests passed: line/arc area, exact bbox, point predicates, curved collision and translation intervals\n");
    return 0;
}
