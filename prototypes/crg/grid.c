// Batch evaluations for a single standalone Python process.
#include <crgBaseLib.h>
#include <math.h>

int road_open(const char *path, double *m) {
    // Keep file coordinates. Default modifiers would re-anchor this road at zero.
    int id = crgLoaderReadFile(path), closed = 0;
    if (id <= 0) return -1;
    if (!crgDataSetGetURange(id,m,m+1) || !crgDataSetGetVRange(id,m+2,m+3)
        || !crgDataSetGetIncrements(id,m+4,m+5)) return -1;
    crgDataSetGetUtilityDataClosedTrack(id,&closed,m+6,m+7);
    m[8] = closed;
    return crgContactPointCreate(id);
}

void grid(int cp, int n, int k, double *u, double *v, double *p) {
    for (int i=0;i<n;i++)
        for (int j=0;j<k;j++,p+=3) {
            if (!crgEvaluv2xy(cp,u[i],v[j],p,p+1) ||
                !crgEvaluv2z(cp,u[i],v[j],p+2))
                p[0]=p[1]=p[2]=NAN;
        }
}

void project(int cp, int n, double *p) {
    for (int i=0;i<n;i++,p+=6) {
        double x,y;
        if (crgEvalxy2uv(cp,p[0],p[1],p+2,p+3) &&
            crgEvaluv2xy(cp,p[2],p[3],&x,&y) &&
            crgEvaluv2z(cp,p[2],p[3],p+4))
            p[5]=hypot(x-p[0],y-p[1]);
    }
}
