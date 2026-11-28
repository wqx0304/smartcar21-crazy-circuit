#ifndef SOUTHLACKFLASH_FUZZY_H
#define SOUTHLACKFLASH_FUZZY_H


typedef struct{
      int stage[9];
      int q[9];
}Fuzzy_s_int;


typedef struct{
      int stage[9];
      float q[9];
}Fuzzy_s_int_float;


inline int Fuzzygetcontrol(Fuzzy_s_int *base,int value)
{
    int i=0;
    int ans;
    int a[3];
    float b[3];
    if(value>base->stage[8]) ans=base->stage[8];
    else if(value<base->stage[0]) ans=base->stage[0];
    else
    {
        while(value>base->stage[i]) i++;
        i--;
        a[0]=base->stage[i+1]-base->stage[i];
        a[1]=value-base->stage[i];
        a[2]=base->stage[i+1]-value;

        b[1]=1-(float)a[1]/a[0];
        b[2]=1-(float)a[2]/a[0];

        ans=b[1]*(base->q[i])+b[2]*(base->q[i+1]);

    }
    return ans;
}



#endif
