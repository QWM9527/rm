from armor import Tracker, cv

def main():
    title = 'RoboMaster | Camera 0 | ESC to exit'
    camera = cv.VideoCapture(0, cv.CAP_V4L2)
    try:
        camera.set(3,1280)
        camera.set(4,720)
        tracker = Tracker('red',fps=camera.get(5) or 30)
        cv.namedWindow(title,cv.WINDOW_NORMAL)
        cv.resizeWindow(title,960,540)
        first = True
        while True:
            ok, frame = camera.read()
            if not ok:
                raise RuntimeError('Camera read failed')
            state,label,obs,score,x,y,w,h = tracker.update(frame)
            if x is not None:
                left, right = round(x-w/2), round(x+w/2)
                top, bottom = round(y-h/2), round(y+h/2)
                center = (round(x), round(y))
                cv.rectangle(frame,(left,top),(right,bottom),(0,255,0),2)
                cv.line(frame,(left,top),(right,bottom),(0,255,255),1,cv.LINE_AA)
                cv.line(frame,(left,bottom),(right,top),(0,255,255),1,cv.LINE_AA)
                cv.circle(frame,center,5,(0,0,0),-1,cv.LINE_AA)
                cv.circle(frame,center,3,(255,255,0),-1,cv.LINE_AA)
                cv.putText(frame,f'({center[0]}, {center[1]})',
                           (max(0,min(left,frame.shape[1]-150)),max(66,top-8)),
                           0,.6,(255,255,0),2,cv.LINE_AA)
            cv.rectangle(frame,(0,0),(560,46),(20,20,20),-1)
            cv.putText(frame,f'RED  {state}  ID: {label or "-"}  Read: {obs or "-"}  ESC: exit',(12,31),0,.78,(70,255,180),2)
            cv.imshow(title,frame)
            if cv.waitKey(1) in (27,113) or cv.getWindowProperty(title,cv.WND_PROP_VISIBLE)<1:
                break
            if first:
                print('Preview active',frame.shape,flush=True)
                first=False
    finally:
        camera.release()
        cv.destroyAllWindows()

if __name__ == '__main__':
    main()
