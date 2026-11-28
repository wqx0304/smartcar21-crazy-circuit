#ifndef CODE_GRAYIMAGECONTOUR_H_
#define CODE_GRAYIMAGECONTOUR_H_


typedef enum{
    EDGEP=0,
    BKOUT=1,
    WROAD=255,
};



#define imageOut processImage

void sobel_getImage(void);
//void OTSU_threshold_global(void);


#endif /* CODE_GRAYIMAGECONTOUR_H_ */
