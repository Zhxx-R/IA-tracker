// Export the exact simulator occupied grid. Merge identical runs vertically.
// The simulator uses 0.4 to clear the spawn region, planning uses 0.8 wide.
#include "simulator/map.hpp"
#include <fstream>
#include <map>
int main(int argc,char** argv) {
    if(argc!=3)return 2;
    simulator::RandomMap world({std::atoi(argv[1]),16,30.,.05,1.},std::hypot(.4,1.),0,0,2.5,0);
    const int w=world.cols(),h=world.rows();
    std::map<std::pair<int,int>,int> previous;
    std::vector<cv::Rect> rectangles;
    for(int j=0;j<h;j++){
        std::map<std::pair<int,int>,int> row;
        for(int i=0;i<w;){
            if(world.ptr()[j*w+i]>0){i++;continue;}
            int a=i++;
            while(i<w && world.ptr()[j*w+i]<=0)i++;
            auto key=std::make_pair(a,i);
            if(previous.count(key))rectangles[previous[key]].height++;
            else{previous[key]=rectangles.size(); rectangles.emplace_back(a,j,i-a,1);}
            row[key]=previous[key];
        }
        previous.swap(row);
    }
    std::ofstream file(argv[2]);
    for(auto r:rectangles)
        file<<(r.x-w/2-.5)*.05<<" "<<(r.y-h/2-.5)*.05<<" "
            <<(r.x+r.width-w/2-.5)*.05<<" "<<(r.y+r.height-h/2-.5)*.05<<"\n";
}
