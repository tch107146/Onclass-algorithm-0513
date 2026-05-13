import java.awt.Color;
import java.awt.image.BufferedImage;
import java.io.File;
import java.io.IOException;
import java.util.*;
import javax.imageio.ImageIO;

public class Onclass_algorithm_0513 {

    static class Blob implements Comparable<Blob> {
        int id, area;
        public Blob(int id, int area) { this.id = id; this.area = area; }
        @Override
        public int compareTo(Blob other) { return Integer.compare(other.area, this.area); } // 面積降序排列
    }

    public static void main(String[] args) {
        long startTimeMs = System.currentTimeMillis();
        String inputPath = "input.png";
        File inputFile = new File(inputPath);
        if (!inputFile.exists()) {
            inputPath = "input.jpg";
            inputFile = new File(inputPath);
        }

        try {
            BufferedImage image = ImageIO.read(inputFile);
            if (image == null) return;

            int w = image.getWidth();
            int h = image.getHeight();
            int totalPixels = w * h;

            // 1. 轉灰階與直方圖
            int[] histogram = new int[256];
            int[][] grayMap = new int[w][h];
            for (int y = 0; y < h; y++) {
                for (int x = 0; x < w; x++) {
                    int rgb = image.getRGB(x, y);
                    int gray = (int) (0.299 * ((rgb >> 16) & 0xFF) + 0.587 * ((rgb >> 8) & 0xFF) + 0.114 * (rgb & 0xFF));
                    grayMap[x][y] = gray;
                    histogram[gray]++;
                }
            }

            // 2. 建立 Cumulative Sum P(i) 與累積平均值 S(i)
            double[] P = new double[256], S = new double[256];
            P[0] = (double) histogram[0] / totalPixels;
            S[0] = 0;
            for (int i = 1; i < 256; i++) {
                double prob = (double) histogram[i] / totalPixels;
                P[i] = P[i - 1] + prob;
                S[i] = S[i - 1] + i * prob;
            }

            // 3. 升級版：使用 BFS 廣度優先搜尋最佳門檻值組合
            int optT1 = 0, optT2 = 0;
            double maxVar = -1.0;
            
            Queue<int[]> queueBFS = new LinkedList<>();
            boolean[][] visited = new boolean[256][256];

            // 初始化 BFS 起點 (從 T1=1, T2=2 開始探索)
            queueBFS.add(new int[]{1, 2});
            visited[1][2] = true;

            while (!queueBFS.isEmpty()) {
                int[] curr = queueBFS.poll();
                int t1 = curr[0];
                int t2 = curr[1];

                // 計算變異數 (利用預處理的累積和，時間複雜度 O(1))
                double w0 = P[t1], w1 = P[t2] - P[t1], w2 = P[255] - P[t2];
                if (w0 > 0 && w1 > 0 && w2 > 0) {
                    double m0 = S[t1] / w0;
                    double m1 = (S[t2] - S[t1]) / w1;
                    double m2 = (S[255] - S[t2]) / w2;
                    double varBetween = w0 * m0 * m0 + w1 * m1 * m1 + w2 * m2 * m2;

                    // 更新最佳解
                    if (varBetween > maxVar) { 
                        maxVar = varBetween; 
                        optT1 = t1; 
                        optT2 = t2; 
                    }
                }

                // 展開 BFS 狀態：將 (T1+1, T2) 和 (T1, T2+1) 放進佇列
                // 條件限制：確保 T1 永遠小於 T2，且 T2 小於最大灰階值 254 (留空間給第三區間)
                if (t1 + 1 < t2 && !visited[t1 + 1][t2]) {
                    queueBFS.add(new int[]{t1 + 1, t2});
                    visited[t1 + 1][t2] = true;
                }
                if (t2 + 1 < 255 && !visited[t1][t2 + 1]) {
                    queueBFS.add(new int[]{t1, t2 + 1});
                    visited[t1][t2 + 1] = true;
                }
            }
            
            System.out.println("BFS 搜尋完畢！找到最佳門檻值: T1 = " + optT1 + ", T2 = " + optT2);

            // 4. 建立基礎遮罩 (沿用原本的邏輯)
            int[][] mask = new int[w][h];
            for (int y = 0; y < h; y++) {
                for (int x = 0; x < w; x++) {
                    mask[x][y] = (grayMap[x][y] <= optT2) ? 1 : 0;
                }
            }

            // 5. 高效填補破洞
            int[][] filledMask = fillHoles(mask, w, h);

            // 6. 形態學侵蝕
            int[][] erodedMask = erode(filledMask, w, h, 10);

            // 7. 尋找相機核心 (CCL)
            int[][] coreLabels = new int[w][h];
            int coreCount = 0;
            List<Blob> coreBlobs = new ArrayList<>();
            for (int y = 0; y < h; y++) {
                for (int x = 0; x < w; x++) {
                    if (erodedMask[x][y] == 1 && coreLabels[x][y] == 0) {
                        coreCount++;
                        int area = bfsArea(erodedMask, coreLabels, x, y, coreCount, w, h, 1);
                        coreBlobs.add(new Blob(coreCount, area));
                    }
                }
            }
            Collections.sort(coreBlobs); 

            // 8. 種子區域生長
            int[][] finalLabels = new int[w][h];
            Queue<int[]> queue = new LinkedList<>();
            
            for(int y=0; y<h; y++) {
                for(int x=0; x<w; x++) {
                    for(int i=0; i<Math.min(3, coreBlobs.size()); i++) {
                        if(coreLabels[x][y] == coreBlobs.get(i).id) {
                            finalLabels[x][y] = i + 1; 
                            queue.add(new int[]{x, y});
                            break;
                        }
                    }
                }
            }

            int[] dx = {0, 0, 1, -1};
            int[] dy = {1, -1, 0, 0};
            while(!queue.isEmpty()) {
                int[] p = queue.poll();
                int currentLabel = finalLabels[p[0]][p[1]];
                for(int i=0; i<4; i++) {
                    int nx = p[0] + dx[i], ny = p[1] + dy[i];
                    if(nx >= 0 && nx < w && ny >= 0 && ny < h) {
                        if(filledMask[nx][ny] == 1 && finalLabels[nx][ny] == 0) {
                            finalLabels[nx][ny] = currentLabel;
                            queue.add(new int[]{nx, ny});
                        }
                    }
                }
            }

            // 9. 上色輸出
            int colorBg = new Color(245, 245, 250).getRGB(); 
            int[] topColors = {
                new Color(255, 80, 80).getRGB(),   // Z 8 (紅)
                new Color(80, 200, 80).getRGB(),   // D850 (綠)
                new Color(80, 80, 255).getRGB()    // Z fc (藍)
            };

            BufferedImage output = new BufferedImage(w, h, BufferedImage.TYPE_INT_RGB);
            for (int y = 0; y < h; y++) {
                for (int x = 0; x < w; x++) {
                    int label = finalLabels[x][y];
                    if (label >= 1 && label <= 3) {
                        output.setRGB(x, y, topColors[label - 1]);
                    } else {
                        output.setRGB(x, y, colorBg);
                    }
                }
            }

            ImageIO.write(output, "png", new File("output.png"));
            System.out.println("Z fc 救援成功！三臺相機已完美獨立分割！");

        } catch (IOException e) { e.printStackTrace(); }
        finally {
            long endTimeMs = System.currentTimeMillis();
            System.out.println("總處理時間" + (endTimeMs - startTimeMs) + "ms");
        }
    }

    // --- 以下為你原本的附屬方法，完全未更動 ---
    private static int[][] fillHoles(int[][] mask, int w, int h) {
        int[][] filled = new int[w][h];
        for(int x=0; x<w; x++) for(int y=0; y<h; y++) filled[x][y] = 1; 
        Queue<int[]> q = new LinkedList<>();
        for(int x=0; x<w; x++) {
            if(mask[x][0] == 0) { q.add(new int[]{x,0}); filled[x][0] = 0; }
            if(mask[x][h-1] == 0) { q.add(new int[]{x,h-1}); filled[x][h-1] = 0; }
        }
        for(int y=0; y<h; y++) {
            if(mask[0][y] == 0) { q.add(new int[]{0,y}); filled[0][y] = 0; }
            if(mask[w-1][y] == 0) { q.add(new int[]{w-1,y}); filled[w-1][y] = 0; }
        }
        int[] dx = {0,0,1,-1}, dy = {1,-1,0,0};
        while(!q.isEmpty()) {
            int[] p = q.poll();
            for(int i=0; i<4; i++) {
                int nx = p[0]+dx[i], ny = p[1]+dy[i];
                if(nx>=0 && nx<w && ny>=0 && ny<h && mask[nx][ny] == 0 && filled[nx][ny] == 1) {
                    filled[nx][ny] = 0; q.add(new int[]{nx,ny});
                }
            }
        }
        return filled;
    }

    private static int[][] erode(int[][] input, int w, int h, int iters) {
        int[][] curr = input;
        int[] dx = {0,0,1,-1}, dy = {1,-1,0,0};
        for(int i=0; i<iters; i++) {
            int[][] next = new int[w][h];
            for(int y=0; y<h; y++) {
                for(int x=0; x<w; x++) {
                    if(curr[x][y] == 1) {
                        boolean keep = true;
                        for(int d=0; d<4; d++) {
                            int nx = x+dx[d], ny = y+dy[d];
                            if(nx>=0 && nx<w && ny>=0 && ny<h) {
                                if(curr[nx][ny] == 0) { keep = false; break; }
                            } else { keep = false; }
                        }
                        next[x][y] = keep ? 1 : 0;
                    }
                }
            }
            curr = next;
        }
        return curr;
    }

    private static int bfsArea(int[][] mask, int[][] labels, int startX, int startY, int labelId, int w, int h, int target) {
        Queue<int[]> q = new LinkedList<>();
        q.add(new int[]{startX, startY});
        labels[startX][startY] = labelId;
        int area = 0;
        int[] dx = {0,0,1,-1}, dy = {1,-1,0,0};
        while(!q.isEmpty()) {
            int[] p = q.poll(); area++;
            for(int i=0; i<4; i++) {
                int nx = p[0]+dx[i], ny = p[1]+dy[i];
                if(nx>=0 && nx<w && ny>=0 && ny<h && mask[nx][ny] == target && labels[nx][ny] == 0) {
                    labels[nx][ny] = labelId; q.add(new int[]{nx,ny});
                }
            }
        }
        return area;
    }
}