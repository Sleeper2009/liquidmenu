// Đường dẫn file của jailbreak. Rootless: /var/jb/...; rootful: /...; RootHide: thư mục jbroot tên ngẫu nhiên nên phải hỏi qua jbroot().
#import <Foundation/Foundation.h>
#ifdef VI_ROOTHIDE
#include <roothide.h>
static inline NSString *LGJBPath(NSString *path) { return jbroot(path); }
#elif defined(VI_ROOTFUL)
static inline NSString *LGJBPath(NSString *path) { return path; }
#else
static inline NSString *LGJBPath(NSString *path) { return [@"/var/jb" stringByAppendingString:path]; }
#endif
