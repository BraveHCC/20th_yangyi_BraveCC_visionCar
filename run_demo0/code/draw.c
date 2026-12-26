/*
 * draw.c
 *
 *  Created on: 2024年11月9日
 *      Author: h-cc
 */
#include "draw.h"


/***原图绘制***/
void draw_ori_line(void)
{
    uint8 line[MT9V03X_H][MT9V03X_W];
    for(int i=0;i<MT9V03X_H;i++)
        for(int j=0;j<MT9V03X_W;j++)
            line[i][j]=0;
        for(int i=0;i<ipts0_num;i++)
        {//画左边线
            int x=(int)(ipts0[i][0]);
            int y=(int)(ipts0[i][1]);
            if(y<MT9V03X_H&&y>0&&x<MT9V03X_W&&x>0)
                line[y][x]=255;
        }
        for(int i=0;i<ipts1_num;i++)
        {//画右边线
            int x=(int)(ipts1[i][0]);
            int y=(int)(ipts1[i][1]);
            if(y<MT9V03X_H&&y>0&&x<MT9V03X_W&&x>0)
                line[y][x]=255;
        }

        for(int i=0;i<far_ipts0_num;i++)
        {//画左边线  远线
            int x=(int)(far_ipts0[i][0]);
            int y=(int)(far_ipts0[i][1]);
            if(y<MT9V03X_H&&y>0&&x<MT9V03X_W&&x>0)
                line[y][x]=255;
        }
        for(int i=0;i<far_ipts1_num;i++)
        {//画右边线  远线
            int x=(int)(far_ipts1[i][0]);
            int y=(int)(far_ipts1[i][1]);
            if(y<MT9V03X_H&&y>0&&x<MT9V03X_W&&x>0)
                line[y][x]=255;
        }

        for(int i=0;i<rpts_num;i++)
        {//归一化中线
            int x=(int) Get_X(rptsn[i][0],rptsn[i][1]);
            int y=(int) Get_Y(rptsn[i][0],rptsn[i][1]);
            if(y<MT9V03X_H&&y>0&&x<MT9V03X_W&&x>0)
                line[y][x]=255;
        }

            int half=3;


        //左边线起始点
        for (int dy = -half; dy <= half; dy++)
              for (int dx = -half; dx <= half; dx++)
              {
                    line[ipts0[0][1]+dy][ipts0[0][0]+dx]=100;
              }
        //右边线起始点
        for (int dy = -half; dy <= half; dy++)
              for (int dx = -half; dx <= half; dx++)
              {
                  line[ipts1[0][1]+dy][ipts1[0][0]+dx]=100;
              }
        //远角点  far_Lpt0_rpts0s_id
        if(far_Lpt0_found){
        int x_far1 = (int)Get_X(far_rpts0s[far_Lpt0_rpts0s_id][0],far_rpts0s[far_Lpt0_rpts0s_id][1]);
        int y_far1 = (int)Get_Y(far_rpts0s[far_Lpt0_rpts0s_id][0],far_rpts0s[far_Lpt0_rpts0s_id][1]);
        for (int dy = -half; dy <= half; dy++)
              for (int dx = -half; dx <= half; dx++)

                    line[y_far1+dy][x_far1+dx]=100;

        }
        if(far_Lpt1_found){
        int x_far2 = (int)Get_X(far_rpts1s[far_Lpt1_rpts1s_id][0],far_rpts1s[far_Lpt1_rpts1s_id][1]);
        int y_far2 = (int)Get_Y(far_rpts1s[far_Lpt1_rpts1s_id][0],far_rpts1s[far_Lpt1_rpts1s_id][1]);
        for (int dy = -half; dy <= half; dy++)
              for (int dx = -half; dx <= half; dx++)

                    line[y_far2+dy][x_far2+dx]=100;
              }




    ips200_show_gray_image(0,0,line[0],MT9V03X_W, MT9V03X_H,MT9V03X_W, MT9V03X_H,0);
}


/***透视图绘制近线***/
void draw_line(void)
{
    uint8 linepic[PICHEIGHT][PICWIDTH];   //[120][188]
    int aim_idx=clip((int16)(aim_distance / sample_dist),0,rptsn_num - 1);
//    memset(linepic,0,sizeof(linepic));
    for(int i=0;i<PICHEIGHT;i++)    //初始化
        for(int j=0;j<PICWIDTH;j++)
            linepic[i][j]=0;

    for(int i=0;i<rpts0s_num;i++)
    {//画左边线
        int y=(int)(rpts0s[i][1]/RATIO+PICOFFSET);
        int x=(int)(rpts0s[i][0]/RATIO+PICOFFSET);
        if(y<PICHEIGHT&&y>0&&x<PICWIDTH&&x>0)
            linepic[y][x]=255;
   }
    for(int i=0;i<rpts1s_num;i++)
    {//画右边线
        int y=(int)(rpts1s[i][1]/RATIO+PICOFFSET);
        int x=(int)(rpts1s[i][0]/RATIO+PICOFFSET);
        if(y<PICHEIGHT&&y>0&&x<PICWIDTH&&x>0)
            linepic[y][x]=255;
    }
    for(int i=0;i<rptsn_num;i++)
    {//画中线
        int y=(int)(rptsn[i][1]/RATIO+PICOFFSET);
        int x=(int)(rptsn[i][0]/RATIO+PICOFFSET);
        if(y<PICHEIGHT&&y>0&&x<PICWIDTH&&x>0)
            linepic[y][x]=255;
    }


    if(Lpt0_found)
    {//画左L角点
        int y=(int)(rpts0s[Lpt0_rpts0s_id][1]/RATIO+PICOFFSET);
        int x=(int)(rpts0s[Lpt0_rpts0s_id][0]/RATIO+PICOFFSET);
        int half=3;
        for (int dy = -half; dy <= half; dy++)
        for (int dx = -half; dx <= half; dx++)
        {
              if(y<PICHEIGHT&&y>0&&x<PICWIDTH&&x>0)
                  linepic[y+dy][x+dx]=100;
        }
    }
    if(Lpt1_found)
    {//画右L角点
        int y=(int)(rpts1s[Lpt1_rpts1s_id][1]/RATIO+PICOFFSET);
        int x=(int)(rpts1s[Lpt1_rpts1s_id][0]/RATIO+PICOFFSET);
        int half=3;
        for (int dy = -half; dy <= half; dy++)
        for (int dx = -half; dx <= half; dx++)
        {
              if(y<PICHEIGHT&&y>0&&x<PICWIDTH&&x>0)
                  linepic[y+dy][x+dx]=100;
        }
    }

    int half=3;

    //预锚点
    int x_aim=rptsn[aim_idx][0]/RATIO+PICOFFSET;
    int y_aim=rptsn[aim_idx][1]/RATIO+PICOFFSET;
    for (int dy = -half; dy <= half; dy++)
          for (int dx = -half; dx <= half; dx++){
                if(y_aim<PICHEIGHT&&y_aim>0&&x_aim<PICWIDTH&&x_aim>0)
                    linepic[y_aim+dy][x_aim+dx]=100;
          }
//    int speed_id = MAX(MIN(50, rptsn_num - 1),0);
//    draw_point2((int)(rptsn[speed_id][1]/RATIO+PICOFFSET),(int)(rptsn[speed_id][0]/RATIO+PICOFFSET));//画速度控制点
    ips200_show_gray_image(0,0,linepic[0],PICWIDTH,PICHEIGHT,PICWIDTH,PICHEIGHT,0);
}

/***透视图绘制远线***/
void draw_far_line(void)
{
    uint8 farlinepic[PICHEIGHT][PICWIDTH];
//    memset(farlinepic,0,sizeof(farlinepic));
    for(int i=0;i<far_rpts0s_num;i++){//画远左边线
        int y=(int)(far_rpts0s[i][1]/RATIO+PICOFFSET);
        int x=(int)(far_rpts0s[i][0]/RATIO+PICOFFSET);
        if(y<PICHEIGHT&&y>0&&x<PICWIDTH&&x>0)
            farlinepic[y][x]=255;
    }
    for(int i=0;i<far_rpts1s_num;i++){//画远右边线
        int y=(int)(far_rpts1s[i][1]/RATIO-100);
        int x=(int)(far_rpts1s[i][0]/RATIO-100);
        if(y<PICHEIGHT&&y>0&&x<PICWIDTH&&x>0)
            farlinepic[y][x]=255;
    }
    for(int i=0;i<rptsn_num;i++){//画中线
        int y=(int)(rptsn[i][1]/RATIO-100);
        int x=(int)(rptsn[i][0]/RATIO-100);
        if(y<PICHEIGHT&&y>0&&x<PICWIDTH&&x>0)
            farlinepic[y][x]=255;
    }
    if(far_Lpt0_found){//画远左L角点
        int y=(int)(far_rpts0s[far_Lpt0_rpts0s_id][1]/RATIO+PICOFFSET);
        int x=(int)(far_rpts0s[far_Lpt0_rpts0s_id][0]/RATIO+PICOFFSET);
        int half=3;
        for (int dy = -half; dy <= half; dy++)
        for (int dx = -half; dx <= half; dx++){
              if(y<PICHEIGHT&&y>0&&x<PICWIDTH&&x>0)
                  farlinepic[y+dy][x+dx]=100;
        }
    }
    if(far_Lpt1_found){//画远右L角点
        int y=(int)(far_rpts1s[far_Lpt1_rpts1s_id][1]/RATIO+PICOFFSET);
        int x=(int)(far_rpts1s[far_Lpt1_rpts1s_id][0]/RATIO+PICOFFSET);
        int half=3;
        for (int dy = -half; dy <= half; dy++)
        for (int dx = -half; dx <= half; dx++){
              if(y<PICHEIGHT&&y>0&&x<PICWIDTH&&x>0)
                  farlinepic[y+dy][x+dx]=100;
        }
    }

    ips200_show_gray_image(0,0,farlinepic[0],PICWIDTH,PICHEIGHT,PICWIDTH,PICHEIGHT,0);
}



/***透视图画预瞄点***/
void draw_aim(void)
{
    int aim_idx=clip((int16)(aim_distance / sample_dist),0,rptsn_num - 1);
    int x_far=rptsn[aim_idx][0]/RATIO+PICOFFSET;
    int y_far=rptsn[aim_idx][1]/RATIO+PICOFFSET;
    draw_point2(x_far,y_far);
}


/***画原图点***/
void draw_ori_point(int x,int y)
{
    if(x>=3&&y>=3&&y<=116&&x<=184){
        int half=3;
        for (int dy = -half; dy <= half; dy++)
        for (int dx = -half; dx <= half; dx++){
            ips200_draw_point(x+dx,y+dy,RGB565_PINK);
        }
    }
}

/***画透视图点***/
void draw_point(int x,int y){  //WHITE
    if(x>=3&&y>=3&&y<=PICHEIGHT-3-1&&x<=PICWIDTH-3-1){
        int half=3;
        for (int dy = -half; dy <= half; dy++)
        for (int dx = -half; dx <= half; dx++){
            ips200_draw_point(x+dx,y+dy,RGB565_WHITE);
        }
    }
}
void draw_point2(int x,int y){  //PINK
    if(x>=3&&y>=3&&y<=PICHEIGHT-3-1&&x<=PICWIDTH-3-1){
        int half=3;
        for (int dy = -half; dy <= half; dy++)
        for (int dx = -half; dx <= half; dx++){
            ips200_draw_point(x+dx,y+dy,RGB565_PINK);
        }
    }
}


//计算原图的x值
float Get_X(float x,float y)
{
    float sx= (H_inv[0][0]*(x-500)+H_inv[0][1]*(y-500)+H_inv[0][2])/(H_inv[2][0]*(x-500)+H_inv[2][1]*(y-500)+H_inv[2][2]);
    return sx;
}

//计算原图的y值
float Get_Y(float x,float y)
{
    float sy= (H_inv[1][0]*(x-500)+H_inv[1][1]*(y-500)+H_inv[1][2])/(H_inv[2][0]*(x-500)+H_inv[2][1]*(y-500)+H_inv[2][2]);
    return sy;
}
