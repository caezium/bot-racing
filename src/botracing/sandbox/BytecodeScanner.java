package botracing.sandbox;

import java.io.ByteArrayInputStream;
import java.io.DataInputStream;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

public final class BytecodeScanner {

    private static final String[] FORBIDDEN = {
        "java/io/", "java/nio/", "java/net/", "java/lang/reflect/", "java/lang/Thread", "java/lang/Runtime",
        "java/lang/System", "java/lang/Process", "java/lang/ClassLoader", "java/util/concurrent/", "java/util/Random",
        "java/util/SplittableRandom", "java/util/Timer", "java/time/", "sun/", "jdk/internal/", "java/awt/", "javax/",
        "java/lang/invoke/MethodHandle;", "java/lang/invoke/VarHandle", "java/util/logging/"
    };
    private static final int ACC_STATIC = 0x0008, ACC_FINAL = 0x0010;

    private BytecodeScanner() {}

    public static List<String> scan(byte[] classBytes, String label) {
        List<String> problems = new ArrayList<>();
        try (DataInputStream in = new DataInputStream(new ByteArrayInputStream(classBytes))) {
            if (in.readInt() != 0xCAFEBABE) {
                problems.add(label + ": not a class file");
                return problems;
            }
            in.readUnsignedShort();
            in.readUnsignedShort();
            int count = in.readUnsignedShort();
            String[] utf8 = new String[count];
            int[] classNameIndex = new int[count];
            int[] natIndex = new int[count];
            int[] refClass = new int[count];
            int[] natName = new int[count];
            for (int i = 1; i < count; i++) {
                int tag = in.readUnsignedByte();
                switch (tag) {
                    case 1 -> utf8[i] = in.readUTF();
                    case 3, 4 -> in.readInt();
                    case 5, 6 -> { in.readLong(); i++; }
                    case 7 -> classNameIndex[i] = in.readUnsignedShort();
                    case 8, 16, 19, 20 -> in.readUnsignedShort();
                    case 9, 10, 11 -> { refClass[i] = in.readUnsignedShort(); natIndex[i] = in.readUnsignedShort(); }
                    case 12 -> { natName[i] = in.readUnsignedShort(); in.readUnsignedShort(); }
                    case 15 -> { in.readUnsignedByte(); in.readUnsignedShort(); }
                    case 17, 18 -> { in.readUnsignedShort(); in.readUnsignedShort(); }
                    default -> {
                        problems.add(label + ": unknown constant tag " + tag);
                        return problems;
                    }
                }
            }
            for (int i = 1; i < count; i++) {
                String s = utf8[i];
                if (s == null) continue;
                for (String bad : FORBIDDEN) {
                    if (s.contains(bad)) {
                        problems.add(label + ": refers to forbidden " + bad.replace('/', '.').replace(";", "") + " (" + shorten(s) + ")");
                        break;
                    }
                }
                if (s.equals("java/lang/Class") || s.contains("Ljava/lang/Class;")) problems.add(label + ": uses java.lang.Class (reflection)");
            }
            for (int i = 1; i < count; i++) {
                if (refClass[i] == 0) continue;
                String owner = utf8[classNameIndex[refClass[i]]];
                String member = utf8[natName[natIndex[i]]];
                if (("java/lang/Math".equals(owner) || "java/lang/StrictMath".equals(owner)) && "random".equals(member))
                    problems.add(label + ": calls Math.random (drivers must be deterministic)");
                if ("java/lang/Object".equals(owner) && ("wait".equals(member) || "notify".equals(member) || "notifyAll".equals(member)))
                    problems.add(label + ": uses Object." + member + " (threads)");
            }
            in.readUnsignedShort();
            in.readUnsignedShort();
            in.readUnsignedShort();
            int interfaces = in.readUnsignedShort();
            for (int i = 0; i < interfaces; i++) in.readUnsignedShort();
            int fields = in.readUnsignedShort();
            for (int f = 0; f < fields; f++) {
                int access = in.readUnsignedShort();
                String name = utf8[in.readUnsignedShort()];
                String descriptor = utf8[in.readUnsignedShort()];
                int attributes = in.readUnsignedShort();
                for (int a = 0; a < attributes; a++) {
                    in.readUnsignedShort();
                    in.skipNBytes(in.readInt());
                }
                boolean isStatic = (access & ACC_STATIC) != 0, isFinal = (access & ACC_FINAL) != 0;
                if (isStatic && !isFinal) problems.add(label + ": static mutable field '" + name + "' (state must live in the instance)");
                if (isStatic && isFinal && !name.startsWith("$") && (descriptor.startsWith("[") || descriptor.startsWith("Ljava/util/")))
                    problems.add(label + ": static final array/collection '" + name + "' is shared mutable state; make it an instance field");
            }
        } catch (IOException | RuntimeException e) {
            problems.add(label + ": could not read class file (" + e.getMessage() + ")");
        }
        return problems;
    }

    private static String shorten(String s) {
        return s.length() > 80 ? s.substring(0, 77) + "..." : s;
    }
}
